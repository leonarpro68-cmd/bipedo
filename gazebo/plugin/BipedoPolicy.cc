// BipedoPolicy: corre policy.onnx del bipedo dentro de Gazebo, en lazo cerrado y en el
// mismo paso de simulacion (sin ROS ni latencia de red de por medio).
//
// Replica el pipeline de mjlab (tarea Bipedo-Flat) y el de referencia_mujoco.py:
//   obs = [gyro_cuerpo(3), gravedad_proyectada(3), comando(3), fase(2),
//          q - q_home(12), qd(12), ultima_accion(12)]          -> 47
//   objetivo = q_home + escala * accion, a 50 Hz
//   par = servo DC (PD + recta par-velocidad) + friccion + amortiguamiento, en cada paso
//
// Comando: gz.msgs.Twist en <topic_cmd>, en convencion ROS respecto al robot
// (linear.x = adelante, linear.y = izquierda, angular.z = giro antihorario). El frente del
// modelo es -x (ESTADO.md, camino 1), asi que a la politica le llega (-x, -y, z).
//
// Estado: gz.msgs.Float_V en <topic_estado> = [v_adelante, v_izquierda, wz, z_torso, caido].

#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/twist.pb.h>

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

namespace bipedo
{
using namespace gz;
using namespace gz::sim;

static std::vector<std::string> Partir(const std::string &_s)
{
  std::vector<std::string> out;
  std::stringstream ss(_s);
  std::string item;
  while (std::getline(ss, item, ','))
    out.push_back(item);
  return out;
}

class BipedoPolicy : public System,
                     public ISystemConfigure,
                     public ISystemPreUpdate,
                     public ISystemReset
{
  // ------------------------------------------------------------------ parametros
  std::string onnxPath;
  double kp{0}, kd{0}, tauSat{0}, vMax{0}, tauLim{0};
  double friccion{0}, amortiguamiento{0}, epsFriccion{0.02};
  double escalaAccion{0.3}, periodoMarcha{0.5}, periodoPolitica{0.02};
  double retardo{0.005};
  double reductora{100.0};
  std::array<double, 3> cmdMin{-0.35, -0.15, -0.8}, cmdMax{0.2, 0.15, 0.8};

  // ------------------------------------------------------------------ entidades
  Model model{kNullEntity};
  Link torso{kNullEntity};
  std::vector<Joint> joints, rotores;
  std::vector<std::string> nombres;
  std::vector<double> qHome;

  // ------------------------------------------------------------------ estado
  std::unique_ptr<Ort::Env> ortEnv;
  std::unique_ptr<Ort::Session> sesion;
  std::vector<float> accion = std::vector<float>(12, 0.f);
  std::vector<double> objetivo;
  std::deque<std::vector<double>> cola;  // retardo del bus
  uint64_t pasosPolitica{0};
  uint64_t iterAnterior{0};
  int decimacion{0}, pasosRetardo{0};
  bool caido{false}, iniciado{false};

  transport::Node nodo;
  transport::Node::Publisher pubEstado;
  std::mutex mtx;
  std::array<double, 3> cmd{0, 0, 0};

  void OnCmd(const msgs::Twist &_m)
  {
    std::lock_guard<std::mutex> lk(mtx);
    const std::array<double, 3> c{-_m.linear().x(), -_m.linear().y(), _m.angular().z()};
    for (int i = 0; i < 3; ++i)
      cmd[i] = std::clamp(c[i], cmdMin[i], cmdMax[i]);
  }

  void PonerPoseHome(EntityComponentManager &_ecm)
  {
    for (size_t i = 0; i < joints.size(); ++i)
    {
      joints[i].ResetPosition(_ecm, {qHome[i]});
      joints[i].ResetVelocity(_ecm, {0.0});
      rotores[i].ResetPosition(_ecm, {reductora * qHome[i]});
      rotores[i].ResetVelocity(_ecm, {0.0});
    }
    std::fill(accion.begin(), accion.end(), 0.f);
    objetivo = qHome;
    cola.assign(pasosRetardo + 1, qHome);
    pasosPolitica = 0;
    caido = false;
    iniciado = false;
  }

public:
  void Configure(const Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm, EventManager &) override
  {
    model = Model(_entity);
    auto leer = [&](const char *k, double &v) {
      if (_sdf->HasElement(k)) v = _sdf->Get<double>(k);
    };
    onnxPath = _sdf->Get<std::string>("onnx");
    leer("kp", kp); leer("kd", kd);
    leer("saturation_effort", tauSat); leer("velocity_limit", vMax); leer("effort_limit", tauLim);
    leer("frictionloss", friccion); leer("damping", amortiguamiento); leer("eps_friccion", epsFriccion);
    leer("escala_accion", escalaAccion); leer("periodo_marcha", periodoMarcha);
    leer("periodo_politica", periodoPolitica); leer("retardo", retardo); leer("reductora", reductora);
    const std::string topicCmd = _sdf->Get<std::string>("topic_cmd", "/bipedo/cmd_vel").first;
    const std::string topicEstado = _sdf->Get<std::string>("topic_estado", "/bipedo/estado").first;

    // Politica y metadatos (orden de articulaciones y pose home salen del propio ONNX).
    ortEnv = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "bipedo");
    Ort::SessionOptions opts;
    opts.SetIntraOpNumThreads(1);
    sesion = std::make_unique<Ort::Session>(*ortEnv, onnxPath.c_str(), opts);
    Ort::AllocatorWithDefaultOptions alloc;
    auto meta = sesion->GetModelMetadata();
    nombres = Partir(meta.LookupCustomMetadataMapAllocated("joint_names", alloc).get());
    for (const auto &s : Partir(meta.LookupCustomMetadataMapAllocated("default_joint_pos", alloc).get()))
      qHome.push_back(std::stod(s));

    torso = Link(model.LinkByName(_ecm, "torso"));
    torso.EnableVelocityChecks(_ecm, true);
    for (const auto &n : nombres)
    {
      Joint j(model.JointByName(_ecm, n));
      Joint r(model.JointByName(_ecm, n.substr(0, n.size() - 6) + "_rotor_joint"));
      if (!j.Valid(_ecm) || !r.Valid(_ecm))
      {
        gzerr << "[BipedoPolicy] falta la articulacion " << n << " o su rotor\n";
        return;
      }
      j.EnablePositionCheck(_ecm, true);
      j.EnableVelocityCheck(_ecm, true);
      r.EnablePositionCheck(_ecm, true);
      joints.push_back(j);
      rotores.push_back(r);
    }

    nodo.Subscribe(topicCmd, &BipedoPolicy::OnCmd, this);
    pubEstado = nodo.Advertise<msgs::Float_V>(topicEstado);
    gzmsg << "[BipedoPolicy] " << onnxPath << " | " << joints.size() << " articulaciones | cmd en "
          << topicCmd << " | estado en " << topicEstado << "\n";
  }

  void Reset(const UpdateInfo &, EntityComponentManager &_ecm) override
  {
    PonerPoseHome(_ecm);
    std::lock_guard<std::mutex> lk(mtx);
    cmd = {0, 0, 0};
  }

  void PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm) override
  {
    if (joints.size() != 12 || _info.paused)
      return;

    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (decimacion == 0)
    {
      decimacion = std::max(1, static_cast<int>(std::lround(periodoPolitica / dt)));
      pasosRetardo = static_cast<int>(std::lround(retardo / dt));
      gzmsg << "[BipedoPolicy] dt=" << dt * 1000 << " ms, politica cada " << decimacion
            << " pasos, retardo " << pasosRetardo << " pasos\n";
      PonerPoseHome(_ecm);
      iterAnterior = _info.iterations;
      return;  // la pose home se aplica en este paso de fisica
    }
    if (!iniciado)
    {
      iniciado = true;
      iterAnterior = _info.iterations;
    }

    std::vector<double> q(12), qd(12);
    for (size_t i = 0; i < 12; ++i)
    {
      auto p = joints[i].Position(_ecm);
      auto v = joints[i].Velocity(_ecm);
      if (!p || !v || p->empty() || v->empty())
        return;  // la fisica aun no relleno los componentes
      q[i] = (*p)[0];
      qd[i] = (*v)[0];
    }
    auto pose = torso.WorldPose(_ecm);
    auto w = torso.WorldAngularVelocity(_ecm);
    auto vl = torso.WorldLinearVelocity(_ecm);
    if (!pose || !w || !vl)
      return;
    const math::Quaterniond &rot = pose->Rot();

    // ---------------------------------------------------------------- politica a 50 Hz
    if ((_info.iterations - iterAnterior) % decimacion == 0)
    {
      std::array<double, 3> c;
      {
        std::lock_guard<std::mutex> lk(mtx);
        c = cmd;
      }
      const math::Vector3d gyro = rot.RotateVectorReverse(*w);
      const math::Vector3d grav = rot.RotateVectorReverse(math::Vector3d(0, 0, -1));
      const double t = pasosPolitica * periodoPolitica;
      const double fase = std::fmod(t, periodoMarcha) / periodoMarcha;
      const bool quieto = std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]) < 0.1;

      std::vector<float> obs;
      obs.reserve(47);
      for (double x : {gyro.X(), gyro.Y(), gyro.Z(), grav.X(), grav.Y(), grav.Z(), c[0], c[1], c[2]})
        obs.push_back(static_cast<float>(x));
      obs.push_back(quieto ? 0.f : static_cast<float>(std::sin(2 * M_PI * fase)));
      obs.push_back(quieto ? 0.f : static_cast<float>(std::cos(2 * M_PI * fase)));
      for (size_t i = 0; i < 12; ++i) obs.push_back(static_cast<float>(q[i] - qHome[i]));
      for (size_t i = 0; i < 12; ++i) obs.push_back(static_cast<float>(qd[i]));
      for (size_t i = 0; i < 12; ++i) obs.push_back(accion[i]);

      auto memInfo = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
      const std::array<int64_t, 2> forma{1, 47};
      Ort::Value entrada = Ort::Value::CreateTensor<float>(memInfo, obs.data(), obs.size(), forma.data(), 2);
      const char *nIn[] = {"obs"};
      const char *nOut[] = {"actions"};
      auto salida = sesion->Run(Ort::RunOptions{nullptr}, nIn, &entrada, 1, nOut, 1);
      const float *a = salida[0].GetTensorData<float>();
      for (size_t i = 0; i < 12; ++i)
      {
        accion[i] = a[i];
        objetivo[i] = qHome[i] + escalaAccion * a[i];
      }
      ++pasosPolitica;

      // Una vez, a 1 s: los rotores deben ir a N veces la articulacion (si no, no hay armadura).
      if (pasosPolitica == static_cast<uint64_t>(1.0 / periodoPolitica))
      {
        double err = 0;
        for (size_t i = 0; i < 12; ++i)
        {
          auto pr = rotores[i].Position(_ecm);
          if (pr && !pr->empty())
            err = std::max(err, std::abs((*pr)[0] / reductora - q[i]));
        }
        if (err > 0.01)
          gzerr << "[BipedoPolicy] los rotores NO siguen a las articulaciones (error " << err
                << " rad): el motor de fisica no aplica la restriccion mimic\n";
        else
          gzmsg << "[BipedoPolicy] rotores mimic OK (error max " << err << " rad)\n";
      }

      // Estado en la convencion del robot (adelante = -x del modelo).
      const math::Vector3d vb = rot.RotateVectorReverse(*vl);
      const double z = pose->Pos().Z();
      if (z < 0.12 && !caido)
      {
        caido = true;
        gzwarn << "[BipedoPolicy] el robot se cayo (z=" << z << ")\n";
      }
      msgs::Float_V est;
      for (double x : {-vb.X(), -vb.Y(), w->Z(), z, caido ? 1.0 : 0.0})
        est.add_data(x);
      pubEstado.Publish(est);
    }

    // ---------------------------------------------------------------- servo en cada paso
    cola.push_back(objetivo);
    const std::vector<double> obj = cola.front();
    cola.pop_front();
    const double vEsquina = vMax * (1.0 + tauLim / tauSat);
    for (size_t i = 0; i < 12; ++i)
    {
      double tau = kp * (obj[i] - q[i]) - kd * qd[i];
      const double v = std::clamp(qd[i], -vEsquina, vEsquina);
      const double tope = std::min(tauSat * (1.0 - v / vMax), tauLim);
      const double piso = std::max(tauSat * (-1.0 - v / vMax), -tauLim);
      tau = std::clamp(tau, piso, tope);
      // Perdidas del servo (en MuJoCo: damping y frictionloss de la articulacion).
      tau -= amortiguamiento * qd[i] + friccion * std::tanh(qd[i] / epsFriccion);
      joints[i].SetForce(_ecm, {tau});
    }
  }
};
}  // namespace bipedo

GZ_ADD_PLUGIN(bipedo::BipedoPolicy, gz::sim::System, bipedo::BipedoPolicy::ISystemConfigure,
              bipedo::BipedoPolicy::ISystemPreUpdate, bipedo::BipedoPolicy::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(bipedo::BipedoPolicy, "bipedo::BipedoPolicy")
