"""Feature 020 (T27, NFR-020-04): ezdxf audits the DXF written by the tests.

Usage: python audit_dxf.py <folder>   (the FEMAPP_DXF_AUDIT_DIR of the tests)
Fails when a file has an error that ezdxf finds, or when there is no file.
"""

import pathlib
import sys

import ezdxf
from ezdxf import recover


def main(folder):
    files = sorted(pathlib.Path(folder).glob("*.dxf"))
    if not files:
        print("audit_dxf: no DXF in", folder)
        return 1
    failed = 0
    for path in files:
        doc, auditor = recover.readfile(str(path))
        if auditor.has_errors:
            failed += 1
            print(f"{path.name}: {len(auditor.errors)} errors")
            for error in auditor.errors:
                print("   ", error.message)
        else:
            print(f"{path.name}: ok, {len(doc.modelspace())} entities")
    print(f"audit_dxf: {len(files)} files, {failed} with errors (ezdxf {ezdxf.__version__})")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
