'''
check_install.py - run this first. It starts Isaac Sim without a window and tells you
which parts of the pick-and-place script will work on your install.

Run:  python check_install.py
'''
from isaacsim import SimulationApp

app = SimulationApp({'headless': True})

import importlib

import omni.kit.app

manager = omni.kit.app.get_app().get_extension_manager()
for name in ('isaacsim.core.api', 'isaacsim.robot.manipulators', 'isaacsim.robot.manipulators.examples'):
    print('enable', name, '->', manager.set_extension_enabled_immediate(name, True))
app.update()

modules = [
    'pxr.PhysxSchema',
    'isaacsim.core.api',
    'isaacsim.core.api.objects',
    'isaacsim.robot.manipulators.examples.franka',
    'isaacsim.robot.manipulators.examples.franka.controllers',
]
for module in modules:
    try:
        importlib.import_module(module)
        print('OK    ', module)
    except Exception as error:
        print('FAILED', module, '->', error)

try:
    from isaacsim.storage.native import get_assets_root_path

    print('assets root:', get_assets_root_path())
except Exception as error:
    print('assets root lookup failed:', error)

app.close()
