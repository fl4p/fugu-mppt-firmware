#!/usr/bin/env python3
# mc_deadman.py DEV SECONDS ARMFILE [ENVFILE [CMD]]: runs on the broker host. If ARMFILE still exists after SECONDS,
# publish `mppt` to pv/log/DEV/cmd (3 tries, 10 s apart) so a device left in `dc 0` resumes tracking.
import os, sys, time
import paho.mqtt.client as mqtt

dev, secs, arm = sys.argv[1], float(sys.argv[2]), sys.argv[3]
envf = sys.argv[4] if len(sys.argv) > 4 and sys.argv[4] else os.path.expanduser("~/pv/fugu-tools/mqtt.env")
cmd = sys.argv[5] if len(sys.argv) > 5 else "mppt"
env = dict(l.strip().split("=", 1) for l in open(envf) if "=" in l and not l.startswith("#"))
end = time.time() + secs
while time.time() < end:
    if not os.path.exists(arm):
        print(time.strftime("%F %T"), dev, "disarmed", flush=True)
        sys.exit(0)
    time.sleep(5)
c = mqtt.Client()
c.username_pw_set(env.get("MQTT_USER"), env.get("MQTT_PASS"))
c.connect(env.get("MQTT_HOST", "127.0.0.1"), int(env.get("MQTT_PORT", 1883)))
c.loop_start()
for i in range(3):
    c.publish(f"pv/log/{dev}/cmd", cmd, qos=0).wait_for_publish(5)
    print(time.strftime("%F %T"), dev, "deadline passed: sent", cmd, i + 1, flush=True)
    time.sleep(10)
c.loop_stop()
os.remove(arm)
