import json, numpy as np, trimesh, os, glob
import os
HERE = globals().get('HERE') or os.path.dirname(os.path.abspath(__file__))
D=os.path.join(HERE,'inventor_export')+os.sep
occs=json.load(open(D+'ocurrencias.json'))
def stlname(doc): return doc.replace(" ","_")[:40]+".stl"
MESH={}
def mesh(doc):
    if doc not in MESH:
        MESH[doc]=trimesh.load(D+stlname(doc), force='mesh')
    return MESH[doc]
for o in occs: o['M']=np.array(o['M'])
def placed(o):
    m=mesh(o['doc']).copy(); m.apply_transform(o['M']); return m
BYOCC={ (o['parent'],o['occ']):o for o in occs}
top=[o for o in occs if o['parent'] is None]
