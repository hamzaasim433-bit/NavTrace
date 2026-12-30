"""Create a separate working copy of a clean WATonomous training checkout."""
import pathlib, shutil, sys
P=pathlib.Path
here=P(__file__).resolve().parent
src=P(sys.argv[1]).resolve()
dest=P(sys.argv[2]).resolve()
if src in dest.parents or dest.exists() or not (src/'watod').exists():
    sys.exit("Pass a training checkout and a new sibling directory")
shutil.copytree(src,dest,ignore=shutil.ignore_patterns('.git','build','install','log'))
for name in ['costmap','map_memory','planner','control']:
    pkg=dest/'src'/'robot'/name
    cm=pkg/'CMakeLists.txt'
    xml=pkg/'package.xml'
    assert (pkg/'src'/f'{name}_node.cpp').exists()
    deps=['sensor_msgs','geometry_msgs','nav_msgs','std_msgs']
    assert 'ament_package()' in cm.read_text() and '</package>' in xml.read_text()
    cm.write_text(cm.read_text().replace('ament_package()', 
        ''.join(f'find_package({d} REQUIRED)\n' for d in deps)+
        f'ament_target_dependencies({name}_node rclcpp {" ".join(deps)})\nament_package()'))
    xml.write_text(xml.read_text().replace('<depend>rclcpp</depend>',
        '<depend>rclcpp</depend>'+''.join(f'\n  <depend>{d}</depend>' for d in deps)))
    shutil.copy(here/'nav.hpp',pkg/'include')
    shutil.copy(here/'ros'/'bridge.hpp',pkg/'include')
    code=(here/'ros'/f'{name}.cpp').read_text()
    (pkg/'src'/f'{name}_node.cpp').write_text(code+"""
int main(int argc,char** argv){
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<Adapter>());
    rclcpp::shutdown();
    return 0;
}
""")
print("Staged",dest)
