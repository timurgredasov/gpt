from pathlib import Path

def test_required_lab5_files_exist():
    root = Path(__file__).resolve().parents[1]
    assert (root / 'urdf' / 'robot_model.urdf.xacro').is_file()
    assert (root / 'worlds' / 'lab5_world.sdf').is_file()
    assert (root / 'my_best_robot_simulation_setup' / 'robot_controller.py').is_file()
