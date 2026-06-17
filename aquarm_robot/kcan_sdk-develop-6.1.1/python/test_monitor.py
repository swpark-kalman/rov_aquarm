from __future__ import annotations

import numpy as np
from kcan_sdk_py import KcanSDK
import time


JOINT_COUNT = 7

class AquarmJointControl:    
    # def __init__(self, name="right", ip="169.254.200.10", rport=21000, lport=21001, dt=2e-3):
    def __init__(self, name="left", ip="169.254.200.11", rport=22000, lport=22001, dt=2e-3):
        self.name = name
        self.ip = ip
        self.rport = rport
        self.lport = lport
        self.dt = dt

        self.sdk = KcanSDK(JOINT_COUNT)
        if not self.sdk.connect(self.ip, self.rport, self.lport):
            raise RuntimeError(f"sdk.connect failed: {self.ip}:{self.rport}:{self.lport}")

        print("connect SDK ...")

        if not self.sdk.send_operational(0x00):
            raise RuntimeError("send_operational failed")
        
        time.sleep(0.1)
        #get NMT states
        nmt_states = self.sdk.get_nmt_states()
        print(self.name, " NMT states:", nmt_states)

        self.sdk.start_sync(self.dt)
        time.sleep(0.3)
        
        q, qdot, effort = self.read_joint_states(timeout_sec=2.0)
        print(self.name, " initial q:", np.array2string(q, precision=5, suppress_small=True))
        print(self.name, " initial qdot:", np.array2string(qdot, precision=5, suppress_small=True))
        print(self.name, " initial effort:", np.array2string(effort, precision=5, suppress_small=True))


    def read_joint_states(self, timeout_sec: float = 2.0) -> np.ndarray:
        t0 = time.time()
        while (time.time() - t0) < timeout_sec:
            pos, vel, tor = self.sdk.get_joint_arrays()
            q = np.array(pos, dtype=float).reshape(-1)
            qdot = np.array(vel, dtype=float).reshape(-1)
            effort = np.array(tor, dtype=float).reshape(-1)
            if q.shape[0] == JOINT_COUNT and qdot.shape[0] == JOINT_COUNT and effort.shape[0] == JOINT_COUNT:
                return q, qdot, effort
            time.sleep(0.01)
        raise RuntimeError("Failed to read joint states from SDK (TPDO)")        

    def shutdown(self):
        print(self.name, " [shutdown] sequence")
        try:
            for nid in range(1, JOINT_COUNT + 1):
                self.sdk.set_run(nid, False)
                time.sleep(0.002)
                print(self.name, " [shutdown] send stop : nid ", nid)
            self.sdk.send_stop(0x00)
            print(self.name, " [shutdown] send NMT stop")
            self.sdk.stop_sync()
            print(self.name, " [shutdown] stop sync")
            self.sdk.disconnect()
            print(self.name, " [shutdown] disconnect")

        except Exception:
            pass

def main():
    app = None
    dt = 2e-3
    try:
        app = AquarmJointControl()    
        while True:                
            time.sleep(dt)

    except KeyboardInterrupt:
        pass

    finally:
        if app is not None:
            app.shutdown()

if __name__ == "__main__":
    main()