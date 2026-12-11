import math


def validate_waypoints(items):
    if not isinstance(items,list) or not 1<=len(items)<=50:
        raise ValueError('A missao deve ter entre 1 e 50 waypoints')
    result=[]
    for item in items:
        if not isinstance(item,dict):
            raise ValueError('Waypoint invalido')
        values=[item.get(k) for k in ('x','y','heading_deg')]
        if not all(type(v) in (int,float) and math.isfinite(v) for v in values):
            raise ValueError('Coordenadas e orientacao devem ser numeros finitos')
        x,y,heading=values
        if abs(x)>60 or abs(y)>60 or not -180<=heading<=180:
            raise ValueError('X/Y entre -60 e 60 m; orientacao entre -180 e 180 graus')
        result.append([x,y,math.radians(heading)])
    return result
