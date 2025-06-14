from threading import Thread
import motioncapture

class MocapWrapper(Thread):
    def __init__(self, mocap_system_type, host_name, body_name):
        Thread.__init__(self)

        self.mocap_system_type = mocap_system_type
        self.host_name = host_name
        self.body_name = body_name

        self.on_pose = None
        self._stay_open = True

        self.start()

    def close(self):
        self._stay_open = False

    def run(self):
        mc = motioncapture.connect(self.mocap_system_type, {'hostname': self.host_name})
        while self._stay_open:
            mc.waitForNextFrame()
            for name, obj in mc.rigidBodies.items():
                if name == self.body_name:
                    if self.on_pose:
                        pos = obj.position
                        self.on_pose([pos[0], pos[1], pos[2], obj.rotation])