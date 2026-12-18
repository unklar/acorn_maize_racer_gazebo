"""Write Gazebo model directories for procedural maize variants."""
import os


def _config(name, desc):
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.11">model.sdf</sdf>
  <description>{desc}</description>
</model>
"""


def _visual_xml(parts, variant, prefix):
    lines = []
    for part in parts:
        if not part.startswith(prefix):
            continue
        lines.append(
            f'''      <visual name="{part}_visual">
        <geometry><mesh><uri>model://{variant}/meshes/{part}.obj</uri></mesh></geometry>
      </visual>'''
        )
    return "\n".join(lines)


def _physical_sdf(name, variant, hs, h, threshold=0.65,
                  stiffness=2.5, damping=0.9, parts=None,
                  lod_enabled=True, lod_activation=3.0,
                  lod_deactivation=4.0, lod_rate=10.0,
                  lod_robot_model="acorn"):
    if parts is None:
        parts = ("base_stalk", "base_leaf", "base_dirt",
                 "upper_stalk", "upper_leaf")
    L = h - hs
    r_col = 0.033
    m_up = 0.24 + 0.055 * (h - 2.0)
    m_base = 0.55
    com = hs + 0.55 * L
    i_xx = m_up * L * L / 12.0
    i_zz = 0.5 * m_up * r_col * r_col
    base_com = hs * 0.5
    b_xx = m_base * hs * hs / 12.0
    b_zz = 0.5 * m_base * r_col * r_col
    base_visuals = _visual_xml(parts, variant, "base_")
    upper_visuals = _visual_xml(parts, variant, "upper_")
    return f"""<?xml version="1.0"?>
<sdf version="1.11">
  <model name="{name}">
    <static>false</static>
    <enable_wind>true</enable_wind>
    <link name="base_link">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <pose>0 0 {base_com:.4f} 0 0 0</pose>
        <mass>{m_base:.4f}</mass>
        <inertia><ixx>{b_xx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{b_xx:.6f}</iyy><iyz>0</iyz><izz>{b_zz:.6f}</izz></inertia>
      </inertial>
      <!-- Anchored lower stem is collision-free so wheels pass it. -->
{base_visuals}
    </link>

    <link name="break_link">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <pose>0 0 0 0 0 0</pose>
        <mass>0.02</mass>
        <inertia><ixx>1e-6</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>1e-6</iyy><iyz>0</iyz><izz>1e-6</izz></inertia>
      </inertial>
    </link>

    <link name="upper_link">
      <pose>0 0 0 0 0 0</pose>
      <enable_wind>true</enable_wind>
      <inertial>
        <pose>0 0 {com:.4f} 0 0 0</pose>
        <mass>{m_up:.4f}</mass>
        <inertia><ixx>{i_xx:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{i_xx:.6f}</iyy><iyz>0</iyz><izz>{i_zz:.6f}</izz></inertia>
      </inertial>
      <collision name="upper_collision">
        <pose>0 0 {hs + L * 0.5:.4f} 0 0 0</pose>
        <geometry><box><size>{2 * r_col:.4f} {2 * r_col:.4f} {L:.4f}</size></box></geometry>
        <surface>
          <friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
          <contact><ode><kp>1e5</kp><kd>10</kd></ode></contact>
        </surface>
      </collision>
{upper_visuals}
    </link>

    <joint name="bend_joint" type="universal">
      <parent>break_link</parent>
      <child>upper_link</child>
      <pose>0 0 {hs:.4f} 0 0 0</pose>
      <axis><xyz>1 0 0</xyz><limit><lower>-1.45</lower><upper>1.45</upper><effort>-1</effort></limit>
        <dynamics><spring_reference>0</spring_reference><spring_stiffness>{stiffness:.2f}</spring_stiffness>
          <damping>{damping:.2f}</damping><friction>0.0</friction></dynamics></axis>
      <axis2><xyz>0 1 0</xyz><limit><lower>-1.45</lower><upper>1.45</upper><effort>-1</effort></limit>
        <dynamics><spring_reference>0</spring_reference><spring_stiffness>{stiffness:.2f}</spring_stiffness>
          <damping>{damping:.2f}</damping><friction>0.0</friction></dynamics></axis2>
    </joint>

    <joint name="anchor_joint" type="fixed">
      <parent>world</parent>
      <child>base_link</child>
      <pose>0 0 0 0 0 0</pose>
    </joint>

    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>base_link</parent_link>
      <child_model>__model__</child_model>
      <child_link>break_link</child_link>
    </plugin>

    <plugin filename="libacorn_maize_break.so" name="acorn::MaizeBreak">
      <bend_joint>bend_joint</bend_joint>
      <bend_threshold>{threshold:.2f}</bend_threshold>
      <settle_delay>0.4</settle_delay>
      <settle_time>0.6</settle_time>
      <settle_linear_speed>0.20</settle_linear_speed>
      <settle_angular_speed>0.60</settle_angular_speed>
      <settle_height>0.26</settle_height>
      <settle_tilt>0.15</settle_tilt>
      <lod_enable>{str(lod_enabled).lower()}</lod_enable>
      <lod_activation_radius>{lod_activation:.2f}</lod_activation_radius>
      <lod_deactivation_radius>{lod_deactivation:.2f}</lod_deactivation_radius>
      <lod_rate>{lod_rate:.2f}</lod_rate>
      <lod_robot_model>{lod_robot_model}</lod_robot_model>
    </plugin>
  </model>
</sdf>
"""


def _static_sdf(name, variant, parts=None):
    if parts is None:
        parts = ("base_stalk", "base_leaf", "base_dirt",
                 "upper_stalk", "upper_leaf")
    base_visuals = _visual_xml(parts, variant, "base_")
    upper_visuals = _visual_xml(parts, variant, "upper_")
    return f"""<?xml version="1.0"?>
<sdf version="1.11">
  <model name="{name}">
    <static>true</static>
    <link name="link">
{base_visuals}
{upper_visuals}
    </link>
  </model>
</sdf>
"""


def write_models(field_dir, variants, threshold=0.65,
                 stiffness=2.5, damping=0.9,
                 lod_enabled=True, lod_activation=3.0,
                 lod_deactivation=4.0, lod_rate=10.0,
                 lod_robot_model="acorn"):
    """variants: list of dicts with name, height, hsplit.  Writes physical and
    static model dirs.  Returns the list with model names."""
    part_names = ("base_stalk", "base_leaf", "base_dirt",
                  "upper_stalk", "upper_leaf")
    out = []
    for v in variants:
        name = v["name"]
        md = os.path.join(field_dir, name)
        os.makedirs(md, exist_ok=True)
        parts = [p for p in part_names
                 if os.path.exists(os.path.join(md, "meshes", p + ".obj"))]
        with open(os.path.join(md, "model.config"), "w") as f:
            f.write(_config(name, "Procedural maize variant"))
        with open(os.path.join(md, "model.sdf"), "w") as f:
            f.write(_physical_sdf(name, name, v["hsplit"], v["height"],
                                  threshold, stiffness, damping, parts,
                                  lod_enabled, lod_activation,
                                  lod_deactivation, lod_rate,
                                  lod_robot_model))
        sn = name + "_static"
        sd = os.path.join(field_dir, sn)
        os.makedirs(sd, exist_ok=True)
        with open(os.path.join(sd, "model.config"), "w") as f:
            f.write(_config(sn, "Procedural maize static visual variant"))
        with open(os.path.join(sd, "model.sdf"), "w") as f:
            f.write(_static_sdf(sn, name, parts))
        v["static_name"] = sn
        out.append(v)
    return out
