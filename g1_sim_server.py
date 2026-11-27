import json
import socket
import time
import mujoco
import mujoco.viewer
import numpy as np
from robot_descriptions import g1_mj_description

# --- 1. Set up non-blocking UDP receiver (port 5005) & telemetry target (port 5006) ---
UDP_IP = "127.0.0.1"
CMD_PORT = 5005
TELEMETRY_PORT = 5006

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, CMD_PORT))
sock.setblocking(False)

# --- 2. Build MuJoCo scene & pin pelvis ---
spec = mujoco.MjSpec.from_file(g1_mj_description.MJCF_PATH)
pelvis = spec.body("pelvis")
if pelvis and pelvis.first_joint():
    spec.delete(pelvis.first_joint())
    pelvis.pos = [0, 0, 0.85]
for key in list(spec.keys):
    spec.delete(key)

# Attach framepos sensors to every robot link (excluding "world")
link_names = [body.name for body in spec.bodies if body.name != "world"]
for name in link_names:
    spec.add_sensor(
        name=f"{name}_pos",
        type=mujoco.mjtSensor.mjSENS_FRAMEPOS,
        objtype=mujoco.mjtObj.mjOBJ_BODY,
        objname=name,
    )

# Add skybox, floor, and lighting
spec.add_texture(
    name="skybox",
    type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
    builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
    rgb1=[0.3, 0.5, 0.7],
    rgb2=[0.0, 0.0, 0.0],
    width=512,
    height=512,
)
spec.add_texture(
    name="grid",
    type=mujoco.mjtTexture.mjTEXTURE_2D,
    builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
    rgb1=[0.2, 0.3, 0.4],
    rgb2=[0.1, 0.15, 0.2],
    width=512,
    height=512,
)
mat_floor = spec.add_material(name="grid_mat", texrepeat=[5, 5], texuniform=True)
mat_floor.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB.value] = "grid"

spec.worldbody.add_light(
    pos=[0, 0, 3.5],
    dir=[0, 0, -1],
    type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    castshadow=True,
)
spec.worldbody.add_geom(
    name="floor",
    type=mujoco.mjtGeom.mjGEOM_PLANE,
    size=[0, 0, 0.05],
    material="grid_mat",
)

# --- 3. Compile model & map actuators + all internal sensors ---
model = spec.compile()
data = mujoco.MjData(model)

actuator_map = {model.actuator(i).name: i for i in range(model.nu)}
all_sensor_names = [model.sensor(i).name for i in range(model.nsensor)]

print(f"Listening for commands on {UDP_IP}:{CMD_PORT}")
print(f"Streaming {len(all_sensor_names)} internal sensors to {UDP_IP}:{TELEMETRY_PORT}")

def get_sensor_reading(model, data, sensor_name):
    sensor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, sensor_name)
    adr = model.sensor_adr[sensor_id]
    dim = model.sensor_dim[sensor_id]
    return data.sensordata[adr : adr + dim]

# --- 4. Simulation & UDP Loop ---
kp = 60.0
kd = 1.5
q_des = np.zeros(model.nu)
step_count = 0

with mujoco.viewer.launch_passive(model, data) as viewer:
    viewer.cam.lookat[:] = [0.0, 0.0, 0.85]
    viewer.cam.distance = 2.2
    viewer.cam.azimuth = 135
    viewer.cam.elevation = -15

    while viewer.is_running():
        step_start = time.time()

        # A. Read incoming joint commands from Terminal 2
        while True:
            try:
                raw, _ = sock.recvfrom(4096)
                cmd = json.loads(raw.decode("utf-8"))
                for joint_name, angle in cmd.items():
                    if joint_name in actuator_map:
                        q_des[actuator_map[joint_name]] = float(angle)
            except BlockingIOError:
                break
            except (json.JSONDecodeError, ValueError) as e:
                print(f"Invalid packet: {e}")

        # B. Apply PD control and step physics
        data.ctrl[:] = kp * (q_des - data.qpos[:model.nu]) - kd * data.qvel[:model.nu]
        mujoco.mj_step(model, data)

        # C. Stream every internal MuJoCo sensor by its exact internal name (~50 Hz)
        step_count += 1
        if step_count % 10 == 0:
            telemetry = {
                name: get_sensor_reading(model, data, name).round(4).tolist()
                for name in all_sensor_names
            }
            sock.sendto(json.dumps(telemetry).encode("utf-8"), (UDP_IP, TELEMETRY_PORT))

        viewer.sync()

        elapsed = time.time() - step_start
        if elapsed < model.opt.timestep:
            time.sleep(model.opt.timestep - elapsed)
