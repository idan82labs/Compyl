import mujoco, numpy as np
xml = r'''<mujoco><option timestep="0.002"/><worldbody>
    <geom name="floor" type="plane" size="0 0 1"/>
    <body pos="0 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/></body>
    <body pos="0.02 0 0.15"><freejoint/><geom type="box" size="0.08 0.08 0.05" mass="5"/></body>
    <body pos="0.03 0.01 0.25"><freejoint/><geom type="box" size="0.06 0.06 0.05" mass="0.5"/></body>
  </worldbody></mujoco>'''
m = mujoco.MjModel.from_xml_string(xml); d = mujoco.MjData(m)
def show(tag):
    mujoco.mj_forward(m,d)
    print(tag, d.ncon, "efc", d.nefc)
    for i in range(d.ncon):
        c=d.contact[i]; print(" ", c.geom, "%.3e"%c.dist, c.exclude, np.round(c.pos,5), np.round(c.frame[:3],4))
show("init")
for i in range(150):
    mujoco.mj_step(m,d)
show("step150"); print(repr(d.qpos))
