# pre: script. The Seeed platform always links the Matter stack, so swap in our builder.
import os

from SCons.Script.SConscript import SConsEnvironment

Import("env")

BUILDER = os.path.join(env["PROJECT_DIR"], "arch", "silabs", "ble_build.py")


def redirect(self, script, *args, **kwargs):
    if str(script).endswith("siliconlab_arduino.py"):
        return SConsEnvironment.SConscript(self, BUILDER, exports={"env": self})
    return SConsEnvironment.SConscript(self, script, *args, **kwargs)


env.AddMethod(redirect, "SConscript")
