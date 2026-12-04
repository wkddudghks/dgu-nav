# 커넥톰 판단 화면(public/worm.html)용 데이터: car_nav/worm_connectome.h → public/worm_net.json
#  차 ESP32가 쓰는 것과 똑같은 뉴런·연결·가중치를 웹에서도 그대로 씀
import json, os, re, sys
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(R, 'car_nav/worm_connectome.h')
h = open(src, encoding='utf-8').read()
def arr(name, conv=int):
    m = re.search(r'WORM_' + name + r'\[[^\]]*\]\s*=\s*\{(.*?)\};', h, re.S)
    return [conv(x.strip().strip('"')) for x in m.group(1).split(',') if x.strip()]
out = {'name': arr('NAME', str), 'kind': arr('KIND'), 'off': arr('OFF'), 'tgt': arr('TGT'), 'w': arr('W'),
       'nose': arr('NOSE'), 'food': arr('FOOD')}
assert len(out['name']) == len(out['kind']) == len(out['off']) - 1 and len(out['tgt']) == len(out['w'])
dst = sys.argv[2] if len(sys.argv) > 2 else os.path.join(R, 'public/worm_net.json')
json.dump(out, open(dst, 'w', encoding='utf-8'), separators=(',', ':'))
print(dst, len(out['name']), '노드', len(out['tgt']), '연결')
