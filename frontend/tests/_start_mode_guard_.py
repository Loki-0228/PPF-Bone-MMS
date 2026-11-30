"""Regression: rejecting an old animation session precedes startup side effects."""
import ast
import importlib.util
import pathlib
import sys
import tempfile
import types
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]

class StartGuardTest(unittest.TestCase):
    def test_old_animation_keeps_control_files_and_state(self):
        source = (ROOT / 'frontend' / '_session_.py').read_text(encoding='utf-8')
        tree = ast.parse(source)
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'FixedSession')
        method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'start')
        module = ast.Module(body=[ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0), method], type_ignores=[])
        fake_package = types.ModuleType('_ppf_guard_test')
        fake_package.__path__ = [str(ROOT / 'frontend')]
        sys.modules[fake_package.__name__] = fake_package
        namespace = {'__package__': fake_package.__name__, 'platform': types.SimpleNamespace(system=lambda: 'Windows')}
        try:
            exec(compile(ast.fix_missing_locations(module), str(ROOT / 'frontend' / '_session_.py'), 'exec'), namespace)
            with tempfile.TemporaryDirectory() as directory:
                path = pathlib.Path(directory)
                command = path / 'command.bat'
                command.write_text('@rem PPF_SESSION_SOLVER_MODE=animation\n')
                names = ('save_and_quit', 'held', 'inputs_updated', 'hold_at_frame', 'stdout.log')
                for name in names:
                    (path / name).write_text('preserve ' + name)
                obj = types.SimpleNamespace(_cmd_path=str(command), _hold_pending=True,
                                            output=types.SimpleNamespace(path=str(path)))
                with self.assertRaises(ValueError):
                    namespace['start'](obj)
                self.assertTrue(obj._hold_pending)
                for name in names:
                    self.assertEqual((path / name).read_text(), 'preserve ' + name)
        finally:
            sys.modules.pop(fake_package.__name__, None)
            sys.modules.pop(fake_package.__name__ + '._bone_trial_options', None)

class LauncherGenerationTest(unittest.TestCase):
    def test_animation_is_rejected_before_generation(self):
        source = (ROOT / 'frontend' / '_r14_product_adapter.py').read_text(encoding='utf-8')
        tree = ast.parse(source)
        functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ('write_launcher', 'render_windows_launcher')]
        namespace = {}
        exec(compile(ast.fix_missing_locations(ast.Module(body=functions, type_ignores=[])), '<adapter>', 'exec'), namespace)
        with self.assertRaisesRegex(ValueError, 'R14_SOLVER_MODE_UNSUPPORTED'):
            namespace['write_launcher'](object(), 'scene', 'output', 'animation')
        with self.assertRaisesRegex(ValueError, 'R14_SOLVER_MODE_INVALID'):
            namespace['render_windows_launcher']('py', 'helper', 'root', 'scene', 'out', 'runtime', solver_mode='animation')

if __name__ == '__main__':
    unittest.main()
