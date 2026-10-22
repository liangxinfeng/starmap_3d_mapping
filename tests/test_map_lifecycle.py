import sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from airy_slam_engine import SlamEngine
from airy_slam_store import load_bundle
from test_slam_backend import scene

class MapLifecycleTests(unittest.TestCase):
    def test_only_explicit_save_publishes_map(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);maps=root/'maps'
            engine=SlamEngine(root/'cache/session1',save_directory=maps)
            self.assertFalse(maps.exists())
            with self.assertRaises(ValueError):engine.save()
            self.assertFalse(maps.exists())
            engine.sample(100.,np.eye(4),scene())
            self.assertTrue((engine.directory/'session_graph.json').is_file())
            self.assertFalse(maps.exists(),'unfinished mapping must not create a saved-map directory')
            manifest=Path(engine.save());self.assertEqual(manifest.parent.parent,maps)
            self.assertEqual(len(load_bundle(manifest)[0]),1)
            before=sorted(str(p.relative_to(maps)) for p in maps.rglob('*'))
            local=SlamEngine(root/'cache/localization',save_directory=maps);local.load(manifest)
            with self.assertRaises(ValueError):local.save()
            self.assertEqual(before,sorted(str(p.relative_to(maps)) for p in maps.rglob('*')))

    def test_failed_save_never_publishes_complete_map(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);maps=root/'maps'
            engine=SlamEngine(root/'cache',save_directory=maps);engine.sample(100.,np.eye(4),scene())
            with patch('airy_slam_store.write_pcd',side_effect=OSError('simulated disk failure')):
                with self.assertRaises(OSError):engine.save()
            self.assertFalse(list(maps.glob('map_*')))
            self.assertFalse(list(maps.rglob('manifest.json')))
            self.assertTrue((engine.directory/'session_graph.json').is_file())

if __name__=='__main__':unittest.main()
