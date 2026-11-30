"""Check that corrupted seal metadata cannot become a fresh-build request."""
import importlib.util
import ast
from pathlib import Path
import sys
import types
from types import SimpleNamespace
import unittest
from unittest.mock import patch


class ResumeClassificationTest(unittest.TestCase):
    def test_only_author_drift_has_the_specific_type(self):
        path = Path(__file__).resolve().parents[1] / 'core' / 'resume_horizon.py'
        spec = importlib.util.spec_from_file_location('probe.core.resume_horizon', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        modules = {}
        for name in ('probe', 'probe.core', 'probe.core.encoder', 'probe.models'):
            package = types.ModuleType(name)
            package.__path__ = []
            modules[name] = package
        stubs = {
            'probe.core.encoder.params': {'_build_param_dict': lambda *a, **k: {'scene': {'fps': 24, 'frames': 11}}},
            'probe.core.encoder.cbor_encode': {'dumps_envelope': lambda *a: b'packet'},
            'probe.core.bone_mass': {'producer_preflight': lambda *a, **k: None},
            'probe.models.groups': {'get_addon_data': lambda scene: SimpleNamespace(state=SimpleNamespace(frame_count=12))},
        }
        for name, attrs in stubs.items():
            item = types.ModuleType(name)
            item.__dict__.update(attrs)
            modules[name] = item
        base = {'sealed_target_frame': 10, 'param_hash': 'different'}
        cases = (({}, module.ResumeParameterDrift),
                 ({'solver_mode': 'retired'}, ValueError),
                 ({'sealed_mesh_pcg_acceptance': 'broken'}, ValueError))
        with patch.dict(sys.modules, modules):
            for extra, expected in cases:
                with self.subTest(extra=extra):
                    with self.assertRaises(expected) as caught:
                        module.prepare_request(SimpleNamespace(scene=None), dict(base, **extra), 5)
                    self.assertIs(type(caught.exception), expected)

    def test_update_operator_horizon_path_does_not_upload(self):
        # Execute the actual operator method while substituting only its host
        # Blender/server dependencies, so branch regressions are observable.
        addon = Path(__file__).resolve().parents[1]
        tree = ast.parse((addon / 'ui' / 'solver.py').read_text(encoding='utf8'))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SOLVER_OT_UpdateParams')
        method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_stage_checkpoint_parameters')
        method.decorator_list = []
        unit = ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[]))
        calls = []
        fake_resume = types.ModuleType('probe.core.resume_horizon')
        fake_resume.ResumeParameterDrift = type('ResumeParameterDrift', (ValueError,), {})
        fake_resume.prepare_request = lambda *a: calls.append('prepare') or 11
        packages = {}
        for name in ('probe', 'probe.core', 'probe.ui'):
            package = types.ModuleType(name)
            package.__path__ = []
            packages[name] = package
        packages['probe.core.resume_horizon'] = fake_resume
        namespace = {'__name__': 'probe.ui.solver', '__package__': 'probe.ui',
                     '_latest_nonzero_checkpoint': lambda: 5,
                     'get_addon_data': lambda scene: SimpleNamespace(state=SimpleNamespace(frame_count=12)),
                     'com': SimpleNamespace(info=SimpleNamespace(response={'sealed_target_frame': 10})),
                     'iface_': lambda text: text, 'Cbor2NotInstalledError': type('Missing', (Exception,), {}),
                     'StageAbort': type('StageAbort', (Exception,), {})}
        exec(compile(unit, str(addon / 'ui' / 'solver.py'), 'exec'), namespace)
        op = SimpleNamespace(_checkpoint_frame=5, _mode=None,
                             _require_current_inputs=lambda context: calls.append('guard'),
                             _stage_parameters=lambda context: calls.append('upload'),
                             report=lambda *args: calls.append('report'))
        with patch.dict(sys.modules, packages):
            namespace['_stage_checkpoint_parameters'](op, SimpleNamespace(scene=None))
        self.assertEqual(op._mode, 'local-finished')
        self.assertEqual(calls.count('prepare'), 1)
        self.assertNotIn('upload', calls)
        calls.clear()
        def drift(*args):
            raise fake_resume.ResumeParameterDrift('author changed')
        fake_resume.prepare_request = drift
        with patch.dict(sys.modules, packages):
            namespace['_stage_checkpoint_parameters'](op, SimpleNamespace(scene=None))
        self.assertIn('upload', calls)


if __name__ == '__main__':
    unittest.main()
