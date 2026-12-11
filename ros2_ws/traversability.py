"""Conservative, quasi-static terrain screening from observed points only."""
import numpy as np

COLORS = {'green':(0.1,1.,.2,1.), 'yellow':(1.,.75,0.,1.),
          'red':(1.,.1,.1,1.), 'unknown':(.65,.65,.65,1.)}
WHEELS = np.array([[.265,.155],[.265,-.155],[-.265,.155],[-.265,-.155]])

def evaluate(points, distance, com, speed=0., envelopes=()):
    result = dict(distance=float(distance), state='unknown', reason='Terreno sem cobertura', z=0.)
    heights=[]
    for offset in WHEELS:
        xy=offset+np.array([distance,0.])
        patch=points[(np.abs(points[:,0]-xy[0])<.055)&(np.abs(points[:,1]-xy[1])<.055)]
        if len(patch)<4:
            return result
        heights.append(float(np.percentile(patch[:,2],90)))
        if np.ptp(patch[:,2])>.075:
            return dict(result,state='red',reason='Degrau ou superficie irregular',z=float(np.median(patch[:,2])))
    heights=np.asarray(heights)
    design=np.column_stack([WHEELS,np.ones(4)])
    a,b,z=np.linalg.lstsq(design,heights,rcond=None)[0]
    result['z']=float(z)
    residual=float(np.max(np.abs(design@np.array([a,b,z])-heights)))
    # Require all four predicted contacts to be close to one support plane.
    if residual>.015:
        return dict(result,state='red',reason='Possivel perda de apoio')
    height=max(.05,float(com[2]))
    margin=min(.265-abs(com[0]-height*a),.155-abs(com[1]-height*b))
    angle=float(np.degrees(np.arctan(np.hypot(a,b))))
    result.update(margin=float(margin),inclination=angle)
    missing_envelope = False
    for envelope in envelopes:
        low, high = envelope['low'], envelope['high']
        patch = points[(points[:,0] >= distance + low[0] - .02)
                       & (points[:,0] <= distance + high[0] + .02)
                       & (points[:,1] >= low[1] - .02)
                       & (points[:,1] <= high[1] + .02)]
        if len(patch) < 4:
            missing_envelope = True
            continue
        relative_height = patch[:,2] - (a*(patch[:,0]-distance)+b*patch[:,1]+z)
        if np.max(relative_height) >= low[2] - .025:
            return dict(result, state='red', reason='Colisao prevista: '+envelope['name'])
    if missing_envelope:
        return dict(result, reason='Terreno desconhecido sob antenas ou suporte')
    belly=points[(np.abs(points[:,0]-distance)<.22)&(np.abs(points[:,1])<.13)]
    if len(belly)<12:
        return result
    clearance=float(np.max(belly[:,2]-(a*(belly[:,0]-distance)+b*belly[:,1]+z)))
    if margin<.025 or angle>25 or clearance>.07:
        return dict(result,state='red',reason='Margem de estabilidade ou altura livre insuficiente')
    if margin<.055 or angle>12 or clearance>.025 or speed>.5:
        return dict(result,state='yellow',reason='Abrandar e verificar apoio')
    return dict(result,state='green',reason='Margem geometrica suficiente a baixa velocidade')
