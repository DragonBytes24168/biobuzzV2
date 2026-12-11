"""Run timed scenarios against the production shooter controller with synthetic encoder inputs.

No game rules, ball physics, hub firmware, or measured motor plant are simulated.
The injected clock affects only test construction; robot construction uses System.nanoTime().
"""
import argparse
from pathlib import Path
import subprocess
import tempfile
from check_shooter import root, stubs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='shooter-scenarios-') as temp:
        temp = Path(temp)
        for name, source in stubs.items():
            target = temp / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(source)
        package = root / 'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
        sources = list(temp.rglob('*.java')) + [
            package / 'subsystems/ShooterVelocityController.java',
            package / 'subsystems/Feeder.java',
            package / 'subsystems/Launcher.java',
            package / 'constants/ShooterConstants.java',
            package / 'opmode/teleop/MainTeleOp.java',
            root / 'tests/ShooterScenarios.java',
        ]
        subprocess.run(['javac', '-d', str(temp / 'classes'), *map(str, sources)], check=True)
        result = subprocess.run([
            'java', '-cp', str(temp / 'classes'),
            'org.firstinspires.ftc.teamcode.subsystems.ShooterScenarios', str(output),
        ], text=True, capture_output=True)
        (output / 'scenario-results.txt').write_text(result.stdout + result.stderr)
        print(result.stdout, end='')
        if result.stderr:
            print(result.stderr, end='')
        result.check_returncode()
        print(f'Trace and results: {output}')


if __name__ == '__main__':
    main()
