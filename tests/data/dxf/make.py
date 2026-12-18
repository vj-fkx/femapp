"""Writes the DXF test files of feature 020 (T18).

The design asked for ezdxf; it is not installed on the development machine,
so these files are written by hand here, each with the structure of its
version (handles and subclass markers from R2000 on, the text in UTF-8 from
2007 on). Run it from this folder: python make.py
"""

VERSIONS = {
    "r12.dxf": "AC1009",
    "r2000.dxf": "AC1015",
    "r2004.dxf": "AC1018",
    "r2007.dxf": "AC1021",
    "r2010.dxf": "AC1024",
    "r2013.dxf": "AC1027",
    "r2018.dxf": "AC1032",
}

LAYER = "Paredes é"


def pairs(items):
    return "".join(f"{code}\n{value}\n" for code, value in items)


class Handles:
    def __init__(self):
        self.next = 0x20

    def __call__(self):
        self.next += 1
        return format(self.next, "X")


def entity(kind, modern, handle, layer, subclass, body):
    out = [(0, kind)]
    if modern:
        out += [(5, handle()), (330, "1F"), (100, "AcDbEntity")]
    out += [(8, layer)]
    if modern and subclass:
        out += [(100, s) for s in subclass]
    return out + body


def write(name, version):
    modern = version >= "AC1015"
    handle = Handles()
    header = [(9, "$ACADVER"), (1, version), (9, "$DWGCODEPAGE"), (3, "ANSI_1252")]
    if modern:
        header += [(9, "$INSUNITS"), (70, 4), (9, "$HANDSEED"), (5, "FFFF")]
    layer_table = [(0, "TABLE"), (2, "LAYER")]
    if modern:
        layer_table += [(5, "2"), (100, "AcDbSymbolTable")]
    layer_table += [(70, 2)]
    for layer, color in (("0", 7), (LAYER, 1)):
        layer_table += [(0, "LAYER")]
        if modern:
            layer_table += [(5, handle()), (100, "AcDbSymbolTableRecord"), (100, "AcDbLayerTableRecord")]
        layer_table += [(2, layer), (70, 0), (62, color), (6, "CONTINUOUS")]
    layer_table += [(0, "ENDTAB")]

    entities = []
    entities += entity("LINE", modern, handle, LAYER, ["AcDbLine"],
                       [(10, 0.0), (20, 0.0), (30, 0.0), (11, 100.0), (21, 0.0), (31, 0.0)])
    entities += entity("CIRCLE", modern, handle, LAYER, ["AcDbCircle"],
                       [(10, 50.0), (20, 50.0), (30, 0.0), (40, 10.0)])
    entities += entity("ARC", modern, handle, "0", ["AcDbCircle"],
                       [(10, 0.0), (20, 0.0), (30, 0.0), (40, 5.0)]
                       + ([(100, "AcDbArc")] if modern else [])
                       + [(50, 0.0), (51, 90.0)])
    entities += entity("POINT", modern, handle, "0", ["AcDbPoint"],
                       [(10, 1.0), (20, 2.0), (30, 3.0)])
    if modern:
        entities += entity("LWPOLYLINE", modern, handle, "0", ["AcDbPolyline"],
                           [(90, 3), (70, 1), (10, 0.0), (20, 0.0), (42, 0.5),
                            (10, 10.0), (20, 0.0), (10, 10.0), (20, 10.0)])
    else:
        entities += [(0, "POLYLINE"), (8, "0"), (66, 1), (10, 0.0), (20, 0.0), (30, 0.0), (70, 1),
                     (0, "VERTEX"), (8, "0"), (10, 0.0), (20, 0.0), (30, 0.0), (42, 0.5),
                     (0, "VERTEX"), (8, "0"), (10, 10.0), (20, 0.0), (30, 0.0),
                     (0, "VERTEX"), (8, "0"), (10, 10.0), (20, 10.0), (30, 0.0),
                     (0, "SEQEND"), (8, "0")]
    entities += entity("MTEXT", modern, handle, "0", ["AcDbMText"],
                       [(10, 0.0), (20, 0.0), (30, 0.0), (40, 2.5), (1, "note")])

    text = (
        pairs([(999, "femapp test file, " + version)])
        + pairs([(0, "SECTION"), (2, "HEADER")] + header + [(0, "ENDSEC")])
        + pairs([(0, "SECTION"), (2, "TABLES")] + layer_table + [(0, "ENDSEC")])
        + pairs([(0, "SECTION"), (2, "ENTITIES")] + entities + [(0, "ENDSEC")])
        + pairs([(0, "EOF")])
    )
    encoding = "utf-8" if version >= "AC1021" else "cp1252"
    newline = "\r\n" if version in ("AC1009", "AC1018", "AC1027") else "\n"
    with open(name, "w", encoding=encoding, newline=newline) as out:
        out.write(text)


def write_text(name, text):
    with open(name, "w", encoding="ascii", newline="\n") as out:
        out.write(text)


def bad_files():
    write_text("truncated.dxf",
               pairs([(0, "SECTION"), (2, "ENTITIES"), (0, "LINE"), (8, "0"), (10, 1.0)]) + "20\n")
    write_text("bad_code.dxf",
               pairs([(0, "SECTION"), (2, "ENTITIES"), (0, "LINE"), (8, "0")]) + "XX\n1.0\n"
               + pairs([(0, "ENDSEC"), (0, "EOF")]))
    write_text("bad_number.dxf",
               pairs([(0, "SECTION"), (2, "ENTITIES"), (0, "LINE"), (8, "0"), (10, "1.0"),
                      (20, "2.0"), (30, "abc"), (0, "ENDSEC"), (0, "EOF")]))
    write_text("version.dxf",
               pairs([(0, "SECTION"), (2, "HEADER"), (9, "$ACADVER"), (1, "AC1006"),
                      (0, "ENDSEC"), (0, "SECTION"), (2, "ENTITIES"), (0, "ENDSEC"), (0, "EOF")]))
    block = [(0, "SECTION"), (2, "BLOCKS"), (0, "BLOCK"), (8, "0"), (2, "LOOP"), (70, 0),
             (10, 0.0), (20, 0.0), (30, 0.0), (0, "INSERT"), (8, "0"), (2, "LOOP"),
             (10, 1.0), (20, 0.0), (30, 0.0), (0, "ENDBLK"), (8, "0"), (0, "ENDSEC")]
    write_text("recursive.dxf",
               pairs(block + [(0, "SECTION"), (2, "ENTITIES"), (0, "INSERT"), (8, "0"),
                              (2, "LOOP"), (10, 0.0), (20, 0.0), (30, 0.0), (0, "ENDSEC"),
                              (0, "EOF")]))
    square = [(0, "SECTION"), (2, "BLOCKS"), (0, "BLOCK"), (8, "0"), (2, "SQ"), (70, 0),
              (10, 0.0), (20, 0.0), (30, 0.0), (0, "LINE"), (8, "0"), (10, 0.0), (20, 0.0),
              (30, 0.0), (11, 1.0), (21, 0.0), (31, 0.0), (0, "ENDBLK"), (8, "0"), (0, "ENDSEC")]
    write_text("zero_scale.dxf",
               pairs(square + [(0, "SECTION"), (2, "ENTITIES"), (0, "INSERT"), (8, "0"),
                               (2, "SQ"), (10, 0.0), (20, 0.0), (30, 0.0), (41, 0.0),
                               (0, "ENDSEC"), (0, "EOF")]))


if __name__ == "__main__":
    for file, version in VERSIONS.items():
        write(file, version)
    bad_files()
