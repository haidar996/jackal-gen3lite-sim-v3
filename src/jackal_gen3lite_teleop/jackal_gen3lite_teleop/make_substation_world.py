import os
import sys

from jackal_gen3lite_teleop.substation_spec import build_items


def link_xml(item):
    x, y, z = item['pos']
    sx, sy, sz = item['size']
    r, g, b, a = item['color']
    collision = ''
    if item['solid']:
        collision = ('<collision name="c"><geometry><box><size>%g %g %g</size></box></geometry>'
                     '</collision>' % (sx, sy, sz))
    return ('<model name="%s"><static>true</static><pose>%g %g %g 0 0 0</pose>'
            '<link name="l">%s<visual name="v"><geometry><box><size>%g %g %g</size></box></geometry>'
            '<material><ambient>%g %g %g %g</ambient><diffuse>%g %g %g %g</diffuse></material>'
            '</visual></link></model>'
            % (item['name'], x, y, z, collision, sx, sy, sz, r, g, b, a, r, g, b, a))


def build_world():
    models = '\n    '.join(link_xml(item) for item in build_items())
    return """<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="substation">
    <physics name="1ms" type="ode"><max_step_size>0.003</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <light type="point" name="light_a"><pose>-2.5 0 3.2 0 0 0</pose><diffuse>1 1 1 1</diffuse><attenuation><range>14</range></attenuation><cast_shadows>false</cast_shadows></light>
    <light type="point" name="light_b"><pose>2.5 0 3.2 0 0 0</pose><diffuse>1 1 1 1</diffuse><attenuation><range>14</range></attenuation><cast_shadows>false</cast_shadows></light>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.2 0.2 0.25 1</background></scene>
    %s
  </world>
</sdf>
""" % models


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'worlds/substation.sdf'
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, 'w') as f:
        f.write(build_world())


if __name__ == '__main__':
    main()
