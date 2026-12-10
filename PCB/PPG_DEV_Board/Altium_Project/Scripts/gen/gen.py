"""Generate PPG_Place.pas (board outline, holes, placement, rules - no routing) from design.py."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design as D

f = lambda v: ('%.4f' % v).rstrip('0').rstrip('.')
place = []
for ref, (x, y, flip) in D.PLACE.items():
    rot = (D.SAVED_ROT[ref] + (180 if flip else 0)) % 360
    place.append("    Place('%s', %s, %s, %d, %s);" % (ref, f(x), f(y), rot, 'True' if ref in D.BOTTOM else 'False'))

tpl = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'PPG_Build.tpl'), encoding='utf-8').read()
# drop the routing procedures (routing is done by hand)
a, b = tpl.index('Procedure Routing;'), tpl.index('Procedure {{ENTRY}};')
tpl = tpl[:a] + tpl[b:]
tpl = tpl.replace('  Routing: 3 mil fan-out at U2, 10 mil elsewhere, 24/12 mil tented vias, GND pour both layers.',
                  '  Board + placement only. Rules preset for routing: 3 mil fan-out, 10 mil tracks, 24/12 mil vias.')
out = (tpl.replace('{{PLACE}}', '\n'.join(place))
          .replace('{{ROUTE_CALL}}', '')
          .replace('{{ENTRY}}', 'PlaceBoard')
          .replace('{{H}}', f(D.H))
          .replace('{{DONE_MSG}}', "'Board outline, mounting holes and placement done. Ready for routing.'"))
out = out.replace('PPG_Build.pas  -  complete board build', 'PPG_Place.pas  -  board + placement')
assert '{{' not in out
open(sys.argv[1], 'w', encoding='utf-8').write(out)
print(len(place), 'parts placed, board %s x %s mm' % (f(D.W), f(D.H)))
