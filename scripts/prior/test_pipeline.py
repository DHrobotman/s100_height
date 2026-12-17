"""Exercise the actual phase parser and unit orchestration without SSH or systemd."""
from pathlib import Path
import shutil
import subprocess
import tempfile
from unittest import TestCase

WRAPPER = r'''
set -eo pipefail
log() { echo "$*" >> "$HOME/events"; }
ssh_rk() { log relay; }
sudo() { log "$@"; }
robot-launch() { log robot-launch; }
journalctl() { :; }
systemctl() {
    local unit=${!#}
    case "$1" in
        is-active) [[ $unit != fdm-walk-preview ]] ;;
        is-failed) return 1 ;;
        show) echo "${INSTANCE:-test}-$unit" ;;
        *) exit 99 ;;
    esac
}
python3() {
    log "$@"
    [[ "$*" != *"--stage ${FAIL:-disabled}"* ]]
}
source "$HOME/s100_height/scripts/cfm_pipeline.sh" "$@"
'''


class PipelineTest(TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name)
        self.events = self.home/'events'
        root = self.home/'s100_height'
        scripts = root/'scripts'
        scripts.mkdir(parents=True)
        shutil.copy(Path(__file__).resolve().parents[1]/'cfm_pipeline.sh',scripts)
        (scripts/'runtime_env.sh').touch()
        install = self.home/'diffusion_fdm_deployment/install'
        install.mkdir(parents=True)
        (install/'setup.bash').touch()
        for name in ['metadata.yaml','global_map.pcd','elevation_map.pcd','localization/poses.npz']:
            p = root/'maps/scene_003'/name
            p.parent.mkdir(parents=True,exist_ok=True)
            p.write_text('test')

    def run_phase(self,*args,fail=False,**env):
        self.events.write_text('')
        result = subprocess.run(['bash','-c',WRAPPER,'wrapper',*args],capture_output=True,text=True,
            env=dict(HOME=str(self.home),PATH='/usr/bin:/bin',XDG_RUNTIME_DIR=str(self.home),
                     S100_SCENE_ROOT=str(self.home/'data'),**env))
        self.assertEqual(result.returncode != 0,fail, result.stdout+result.stderr)
        return self.events.read_text()

    def test_numbered_maps(self):
        maps = self.home/'s100_height/maps'
        for n in (1,2,4,8,12,1000):
            name = f'scene_{n:03d}'
            shutil.copytree(maps/'scene_003', maps/name)
            self.assertIn(str(maps/name),self.run_phase('perception', f'scene{n}'))
        external = self.home/'data/scene_004'
        shutil.copytree(maps/'scene_003',external)
        for arg in ('scene4','scene004','scene_004'):
            self.assertIn(str(external),self.run_phase('perception',arg))
        self.assertIn(str(maps/'scene_004'),self.run_phase('perception','prior_scene:=maps/scene_004'))
        self.assertEqual(self.run_phase('perception','scene4','--check'),'')
        (external/'global_map.pcd').unlink()
        for arg in ('scene4','scene5','scene4_interrupted','scene_004/../scene_003'):
            self.assertEqual(self.run_phase('perception',arg,fail=True),'')
        self.run_phase('navigation','scene4',fail=True)

    def test_split_and_restart(self):
        log = self.run_phase('perception','scene3')
        self.assertIn('--auto-relocalize',log)
        self.assertIn('scene_003',log)
        self.assertNotIn('relay',log)
        self.assertNotIn('--unit=fdm-walk-preview',log)
        for phase in ('navigation','restart-navigation'):
            log = self.run_phase(phase,'publish_commands:=false')
            self.assertNotIn('robot-launch',log)
            self.assertNotIn('stop fdm-mapping',log)
            self.assertNotIn('--unit=fdm-prior-elevation',log)
            self.assertIn('height_topic:=/elevation/fused',log)
            self.assertIn('publish_commands:=false',log)
            self.assertIn('planner_mode:=cfm_mppi',log)
            self.assertLess(log.index('--stage perception'),log.index('relay'))
            self.assertLess(log.index('--stage navigation'),log.index('--unit=fdm-walk-preview'))

    def test_direct_cfm_override(self):
        self.run_phase('perception','scene3')
        run = self.run_phase('navigation','planner_mode:=cfm','publish_commands:=false')
        self.assertIn('planner_mode:=cfm',run)
        self.assertNotIn('planner_mode:=cfm_mppi',run)

    def test_fail_closed(self):
        self.run_phase('navigation',fail=True)
        self.run_phase('perception','scene3')
        for env in [dict(FAIL='perception'),dict(FAIL='navigation'),dict(INSTANCE='different')]:
            log = self.run_phase('navigation',fail=True,**env)
            self.assertNotIn('--unit=fdm-walk-preview',log)
            self.assertNotIn('stop fdm-mapping',log)
        self.run_phase('navigation','height_topic:=/bypass',fail=True)

    def test_live_and_one_click(self):
        log = self.run_phase('perception','live')
        self.assertNotIn('--auto-relocalize',log)
        self.assertIn('height_topic:=/elevation_mapping_node/height_map',self.run_phase('navigation'))
        self.run_phase('relocalize',fail=True)
        log = self.run_phase('scene3','publish_commands:=false')
        self.assertIn('--auto-relocalize',log)
        self.assertIn('--unit=fdm-walk-preview',log)
