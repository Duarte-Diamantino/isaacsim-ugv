import urllib.request,json
base='http://127.0.0.1:8765'
maps=json.load(urllib.request.urlopen(base+'/api/maps',timeout=5))
print(len(maps),'map files')
data=json.load(urllib.request.urlopen(base+'/api/preview?id=forest_20261106_150214.db',timeout=30))
print(data.get('count'),len(data.get('points',[])),data.get('error'))
assert len(data['points'])>0
