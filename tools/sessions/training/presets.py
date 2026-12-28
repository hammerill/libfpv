"""Trial presets for the replay: the built-in Air65 II with fitted values swapped in.

    write_trial(data_dir, name, quad={...}, motor={...}, propeller={...}, battery={...})

writes <data_dir>/presets/{quad,motor,propeller,battery}/<name>*.json from the built-in
files in assets/presets, with the given keys replaced, and returns the quad's preset name.
"""
import os, json

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
BUILTIN = dict(quad='betafpv-air65-ii', motor='betafpv-0702-25000kV', propeller='gemfan-1219s-3',
               battery='betafpv-lava-ii-1s-320mah')


def builtin(kind):
    return json.load(open(os.path.join(REPO, 'assets', 'presets', kind, BUILTIN[kind] + '.json')))


def write_trial(data_dir, name, quad=None, motor=None, propeller=None, battery=None):
    parts = {}
    for kind, over in (('motor', motor), ('propeller', propeller), ('battery', battery)):
        p = builtin(kind)
        p.update(over or {})
        p['name'] = f'{p["name"]} ({name})'
        p['fileName'] = f'{BUILTIN[kind]}-{name}'
        p['buildIn'] = False
        parts[kind] = p
    q = builtin('quad')
    q.update(quad or {})
    q['name'] = f'{q["name"]} ({name})'
    q['fileName'] = f'{BUILTIN["quad"]}-{name}'
    q['buildIn'] = False
    q['motor'], q['propeller'], q['battery'] = parts['motor']['name'], parts['propeller']['name'], parts['battery']['name']
    for kind, p in list(parts.items()) + [('quad', q)]:
        d = os.path.join(data_dir, 'presets', kind)
        os.makedirs(d, exist_ok=True)
        json.dump(p, open(os.path.join(d, p['fileName'] + '.json'), 'w'), indent=4)
    # the quad's Betaflight diff goes with it
    src = os.path.join(REPO, 'assets', 'presets', 'quad', BUILTIN['quad'] + '.diff.txt')
    if os.path.exists(src):
        open(os.path.join(data_dir, 'presets', 'quad', q['fileName'] + '.diff.txt'), 'w').write(open(src).read())
    return q['name']
