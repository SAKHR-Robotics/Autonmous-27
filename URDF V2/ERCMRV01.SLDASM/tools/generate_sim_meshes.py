#!/usr/bin/env python3
"""Generate lighter Gazebo visual meshes without modifying SolidWorks exports.

Requires the system VTK Python module (python3-vtk9 on Ubuntu).
"""

import argparse
from pathlib import Path

import vtk


PACKAGE_DIR = Path(__file__).resolve().parents[1]
DEFAULT_MESH_DIR = PACKAGE_DIR / 'meshes'
DEFAULT_OUTPUT_DIR = DEFAULT_MESH_DIR / 'sim'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('meshes', nargs='*', type=Path,
                        help='source STL meshes (defaults to all STL files in meshes/)')
    parser.add_argument('--output-dir', type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument('--target-reduction', type=float, default=0.99)
    parser.add_argument('--minimum-triangles', type=int, default=50000,
                        help='skip smaller meshes when no explicit inputs are given')
    args = parser.parse_args()
    if not 0.0 < args.target_reduction < 1.0:
        parser.error('--target-reduction must be between 0 and 1')

    meshes = args.meshes or sorted(DEFAULT_MESH_DIR.glob('*.STL'))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    for mesh_path in meshes:
        reader = vtk.vtkSTLReader()
        reader.SetFileName(str(mesh_path))
        reader.Update()
        source = reader.GetOutput()
        if source.GetNumberOfPolys() == 0:
            raise RuntimeError(f'No triangles found in {mesh_path}')
        if not args.meshes and source.GetNumberOfPolys() < args.minimum_triangles:
            print(f'{mesh_path.name}: skipped ({source.GetNumberOfPolys()} triangles)')
            continue

        decimator = vtk.vtkQuadricDecimation()
        decimator.SetInputData(source)
        decimator.SetTargetReduction(args.target_reduction)
        decimator.Update()
        simplified = decimator.GetOutput()
        if simplified.GetNumberOfPolys() == 0:
            raise RuntimeError(f'Mesh decimation produced an empty mesh for {mesh_path}')

        output_path = args.output_dir / mesh_path.name
        writer = vtk.vtkSTLWriter()
        writer.SetFileName(str(output_path))
        writer.SetFileTypeToBinary()
        writer.SetInputData(simplified)
        if writer.Write() != 1:
            raise RuntimeError(f'Failed to write {output_path}')

        print(f'{mesh_path.name}: {source.GetNumberOfPolys()} -> '
              f'{simplified.GetNumberOfPolys()} triangles '
              f'({output_path.stat().st_size} bytes)')


if __name__ == '__main__':
    main()
