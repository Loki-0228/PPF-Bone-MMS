"""Assemble a multi-GPU sparse release package for the PPF-Bone MMS plugin.

Layout produced under --output:
  PPFBone/                    CPU-always core (MmsPPFBone.dll, ppf_mms_bridge.dll, licenses/)
  cuda_tiers/
    cu12/                     Optional SM 6.1..12.0 tier (CUDA 12.x + cudart64_12.dll)
    cu13/                     Optional SM 7.5..12.0 tier (CUDA 13.0+ + cudart64_13.dll)
  setup-gpu-env.bat           One-click GPU/driver detector, tier deployer, and optional external Python config
  tier-manifest.json          Machine-readable description of packaged sparse tiers
"""
from pathlib import Path
import argparse
import json
import shutil

TIER_SPECS = {
    'cu12': {
        'label': 'CUDA 12.x Sparse Legacy+Modern (Pascal SM 6.1 through Blackwell SM 12.0)',
        'min_sm': 61,
        'cubins': [61, 75, 86, 89, 90, 100, 120],
        'min_cuda_major': 12,
        'cudart': 'cudart64_12.dll',
    },
    'cu13': {
        'label': 'CUDA 13.0+ Sparse Modern (Turing SM 7.5 through Blackwell SM 12.0)',
        'min_sm': 75,
        'cubins': [75, 86, 89, 90, 100, 120],
        'min_cuda_major': 13,
        'cudart': 'cudart64_13.dll',
    },
}


def copy_tier(tier_name: str, bridge_dll: Path, backend_dll: Path, cudart_dll: Path, dst_root: Path) -> dict:
    for p in (bridge_dll, backend_dll, cudart_dll):
        if not p.is_file():
            raise SystemExit(f'Missing {tier_name} input: {p}')
    tier_dir = dst_root / 'cuda_tiers' / tier_name
    tier_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(bridge_dll, tier_dir / 'ppf_mms_bridge_cuda.dll')
    shutil.copy2(backend_dll, tier_dir / 'libsimbackend_cuda.dll')
    shutil.copy2(cudart_dll, tier_dir / cudart_dll.name)
    spec = dict(TIER_SPECS[tier_name])
    spec['files'] = ['ppf_mms_bridge_cuda.dll', 'libsimbackend_cuda.dll', cudart_dll.name]
    return spec


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--plugin-dir', type=Path, required=True,
                        help='Built PPFBone plugin directory containing MmsPPFBone.dll and CPU ppf_mms_bridge.dll')
    parser.add_argument('--cu12-bridge', type=Path, help='CUDA 12.x ppf_mms_bridge.dll')
    parser.add_argument('--cu12-backend', type=Path, help='CUDA 12.x libsimbackend_cuda.dll')
    parser.add_argument('--cu12-cudart', type=Path, help='CUDA 12.x cudart64_12.dll')
    parser.add_argument('--cu13-bridge', type=Path, help='CUDA 13.0+ ppf_mms_bridge.dll')
    parser.add_argument('--cu13-backend', type=Path, help='CUDA 13.0+ libsimbackend_cuda.dll')
    parser.add_argument('--cu13-cudart', type=Path, help='CUDA 13.0+ cudart64_13.dll')
    parser.add_argument('--output', type=Path, required=True, help='New output directory for the sparse GPU release')
    parser.add_argument('--overwrite', action='store_true', help='Replace an existing output directory')
    args = parser.parse_args()

    source = args.source_root.resolve(strict=True)
    plugin_src = args.plugin_dir.resolve(strict=True)
    for req in ('MmsPPFBone.dll', 'ppf_mms_bridge.dll'):
        if not (plugin_src / req).is_file():
            raise SystemExit(f'Required CPU plugin file missing: {plugin_src / req}')

    setup_bat = source / 'mms/scripts/setup-gpu-env.bat'
    if not setup_bat.is_file():
        raise SystemExit(f'Missing setup script: {setup_bat}')

    output = args.output.resolve()
    if output.exists():
        if not args.overwrite:
            raise SystemExit(f'Output directory already exists: {output} (pass --overwrite to replace)')
        shutil.rmtree(output)

    plugin_dst = output / 'PPFBone'
    plugin_dst.mkdir(parents=True)
    shutil.copy2(plugin_src / 'MmsPPFBone.dll', plugin_dst / 'MmsPPFBone.dll')
    shutil.copy2(plugin_src / 'ppf_mms_bridge.dll', plugin_dst / 'ppf_mms_bridge.dll')
    if (plugin_src / 'licenses').is_dir():
        shutil.copytree(plugin_src / 'licenses', plugin_dst / 'licenses')

    tiers = {}
    if any((args.cu12_bridge, args.cu12_backend, args.cu12_cudart)):
        if not all((args.cu12_bridge, args.cu12_backend, args.cu12_cudart)):
            raise SystemExit('Provide all three of --cu12-bridge, --cu12-backend, --cu12-cudart')
        tiers['cu12'] = copy_tier('cu12', args.cu12_bridge, args.cu12_backend, args.cu12_cudart, output)

    if any((args.cu13_bridge, args.cu13_backend, args.cu13_cudart)):
        if not all((args.cu13_bridge, args.cu13_backend, args.cu13_cudart)):
            raise SystemExit('Provide all three of --cu13-bridge, --cu13-backend, --cu13-cudart')
        tiers['cu13'] = copy_tier('cu13', args.cu13_bridge, args.cu13_backend, args.cu13_cudart, output)

    shutil.copy2(setup_bat, output / 'setup-gpu-env.bat')
    manifest = {
        'schema': 'ppf.mms.sparse-gpu-release.v1',
        'plugin_dir': 'PPFBone',
        'default_mode': 'cpu',
        'tiers': tiers,
    }
    (output / 'tier-manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(json.dumps({'output': str(output), 'tiers': list(tiers.keys())}, indent=2))


if __name__ == '__main__':
    main()
