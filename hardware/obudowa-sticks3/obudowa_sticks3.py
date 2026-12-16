"""
Obudowa (uchwyt) na M5StickS3 dla LIFT UP - model parametryczny w Blenderze.
Warianty: sztanga (rzep), kostka (rzep), klips (pasek spodni).

Uruchomienie (Blender 4.x / 5.x):
  blender --background --python obudowa_sticks3.py
albo bez Blendera GUI (pip install bpy):
  python3 obudowa_sticks3.py

Powstaja pliki STL + .blend w folderze ./wyniki/.
Wszystkie wymiary w milimetrach. Os X = wzdluz urzadzenia i gryfu, Y = w poprzek, Z = do gory.
"""
import math
import os
import sys

import bpy  # bpy najpierw (pip-owy bpy dopiero wtedy udostepnia bmesh)
import bmesh

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wyniki")

# ---------------- PARAMETRY ----------------
# M5StickS3 wg docs.m5stack.com/en/core/StickS3: 48.0 x 24.0 x 15.0 mm, 20 g
DEV_L, DEV_W, DEV_H = 48.0, 24.0, 15.0
LUZ = 0.3                 # luz na strone (PETG; przy ciasnym wydruku zwieksz do 0.4)
SCIANKA = 2.4             # grubosc scianek naroznikow
R_ZEWN = 3.0              # zaokraglenie naroznikow obudowy
NAROZNIK = 6.0            # dlugosc ramion naroznikow "L" (reszta bokow otwarta: przyciski, USB, Grove, Hat)
WYS_NAROZNIKA = 6.0       # wysokosc naroznikow nad dnem kieszeni (stick ma 15 mm)
DNO = 3.8                 # dno kieszeni (miesci gniazdo magnesu 3.1 mm + 0.7 mm nad tunelem)

RZEP_SZER = 20.0          # pasek rzepowy 2 cm
TUNEL_SZER = RZEP_SZER + 3.0
TUNEL_WYS = 3.5
SCIANKA_TUNELU = 1.6      # scianka miedzy tunelem a wglebieniem

# Magnes sticka: wg oficjalnego modelu 3D M5Stack (M5_Hardware/Products/K150_StickS3/Structures/StickS3.stl)
# w tylnej sciance jest jeden okragly otwor na magnes O12 mm dokladnie na srodku (12 / 24 mm od krawedzi).
# Dlatego w obudowie jest JEDNO gniazdo O12 na srodku, naprzeciw magnesu sticka.
MAGNES_D, MAGNES_H = 13.0, 3.0   # magnes neodymowy walcowy 13 x 3 mm N38 (albo stalowy krazek 12-13 mm)
MAGNES_LUZ_D, MAGNES_LUZ_H = 0.3, 0.1

# Klips na pasek spodni
KLIPS_GRUB = 2.4          # grubosc jezyka klipsa (PETG sprezynuje)
KLIPS_SZCZELINA = 4.0     # szczelina na pasek (pasek ok. 3-4 mm)
KLIPS_ZACZEP = 1.6        # wysokosc garbu zaczepu przy wejsciu (zweza szczeline)
KLIPS_GRZBIET = 4.0       # dlugosc polaczenia jezyka z korpusem (gora klipsa)

WARIANTY = {
    # nazwa: (rodzaj, promien wglebienia, glebokosc wglebienia)
    "sztanga": ("rzep", 14.5, 5.5),   # gryf olimpijski 28 mm (pasuje tez 25 mm i 29 mm)
    "kostka": ("rzep", 0, 0),         # plaski spod na kostke (bez wglebienia)
    "klips": ("klips", 0, 0),         # klips za pasek spodni
}
# -------------------------------------------

POCKET_L = DEV_L + 2 * LUZ
POCKET_W = DEV_W + 2 * LUZ
OUT_L = POCKET_L + 2 * SCIANKA
OUT_W = POCKET_W + 2 * SCIANKA


def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = "METRIC"
    bpy.context.scene.unit_settings.scale_length = 0.001
    bpy.context.scene.unit_settings.length_unit = "MILLIMETERS"


def mesh_obj(name, bm):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    return ob


def rounded_prism(name, L, W, z0, z1, r, seg=12):
    """Prostopadloscian z zaokraglonymi pionowymi krawedziami."""
    pts = []
    corners = [(L / 2 - r, W / 2 - r, 0), (-L / 2 + r, W / 2 - r, 90),
               (-L / 2 + r, -W / 2 + r, 180), (L / 2 - r, -W / 2 + r, 270)]
    for cx, cy, a0 in corners:
        for i in range(seg + 1):
            a = math.radians(a0 + 90 * i / seg)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    bm = bmesh.new()
    bot = [bm.verts.new((x, y, z0)) for x, y in pts]
    top = [bm.verts.new((x, y, z1)) for x, y in pts]
    bm.faces.new(list(reversed(bot)))
    bm.faces.new(top)
    n = len(pts)
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new((bot[i], bot[j], top[j], top[i]))
    return mesh_obj(name, bm)


def box(name, x0, x1, y0, y1, z0, z1):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    for v in bm.verts:
        v.co.x = x0 if v.co.x < 0 else x1
        v.co.y = y0 if v.co.y < 0 else y1
        v.co.z = z0 if v.co.z < 0 else z1
    return mesh_obj(name, bm)


def cylinder(name, r, depth, loc, axis="Z", seg=96):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, segments=seg, radius1=r, radius2=r, depth=depth)
    ob = mesh_obj(name, bm)
    if axis == "X":
        ob.rotation_euler = (0, math.radians(90), 0)
    ob.location = loc
    return ob


def union(target, other):
    m = target.modifiers.new("add", "BOOLEAN")
    m.operation = "UNION"
    m.solver = "EXACT"
    m.object = other
    bpy.context.view_layer.objects.active = target
    bpy.ops.object.modifier_apply(modifier=m.name)
    bpy.data.objects.remove(other, do_unlink=True)


def subtract(target, cutter):
    m = target.modifiers.new("cut", "BOOLEAN")
    m.operation = "DIFFERENCE"
    m.solver = "EXACT"
    m.object = cutter
    bpy.context.view_layer.objects.active = target
    bpy.ops.object.modifier_apply(modifier=m.name)
    bpy.data.objects.remove(cutter, do_unlink=True)


def build(wariant):
    rodzaj, r_rowka, gl_rowka = WARIANTY[wariant]
    big = 100.0
    md = MAGNES_D + MAGNES_LUZ_D
    mh = MAGNES_H + MAGNES_LUZ_H

    if rodzaj == "rzep":
        z_tunel0 = gl_rowka + SCIANKA_TUNELU
        z_tunel1 = z_tunel0 + TUNEL_WYS
        z_spod = 0.0
        z_dno = z_tunel1 + DNO
    else:  # klips: jezyk 0..KLIPS_GRUB, szczelina, potem korpus
        z_spod = KLIPS_GRUB + KLIPS_SZCZELINA
        z_dno = z_spod + DNO
    z_top = z_dno + WYS_NAROZNIKA

    body = rounded_prism(f"obudowa_{wariant}", OUT_L, OUT_W, 0.0, z_top, R_ZEWN)

    # kieszen na sticka
    subtract(body, box("kieszen", -POCKET_L / 2, POCKET_L / 2, -POCKET_W / 2, POCKET_W / 2, z_dno, z_top + 1))
    # otwarte boki (zostaja tylko narozniki L)
    xa = POCKET_L / 2 - NAROZNIK
    ya = POCKET_W / 2 - NAROZNIK
    subtract(body, box("bok_dlugi", -xa, xa, -big, big, z_dno, z_top + 1))
    subtract(body, box("bok_krotki", -big, big, -ya, ya, z_dno, z_top + 1))

    if rodzaj == "rzep":
        # wglebienie pod gryf / kostke (walec wzdluz X)
        if gl_rowka > 0:
            subtract(body, cylinder("rowek", r_rowka, OUT_L + 10, (0, 0, gl_rowka - r_rowka), axis="X", seg=192))
        # tunel na pasek rzepowy - w poprzek (Y)
        subtract(body, box("tunel", -TUNEL_SZER / 2, TUNEL_SZER / 2, -big, big, z_tunel0, z_tunel1))
    else:
        # szczelina klipsa: otwarta od strony -X, grzbiet (polaczenie) po stronie +X
        subtract(body, box("szczelina", -big, OUT_L / 2 - KLIPS_GRZBIET, -big, big, KLIPS_GRUB, z_spod))
        # garb zaczepu na jezyku przy wejsciu (walec wzdluz Y) - trzyma pasek
        garb = cylinder("garb", KLIPS_ZACZEP, OUT_W, (-OUT_L / 2 + 6.0, 0, KLIPS_GRUB), axis="X", seg=48)
        garb.rotation_euler = (math.radians(90), 0, 0)
        union(body, garb)
        # skos na wejsciu (latwiej wsunac pasek): sciecie dolnej krawedzi korpusu przy wejsciu
        skos = box("skos", -2.5, 2.5, -big, big, -2.5, 2.5)
        skos.rotation_euler = (0, math.radians(45), 0)
        skos.location = (-OUT_L / 2, 0, z_spod)
        subtract(body, skos)

    # gniazdo magnesu (od gory, na srodku dna kieszeni = naprzeciw magnesu sticka)
    subtract(body, cylinder("magnes", md / 2, mh * 2, (0, 0, z_dno), seg=96))

    # sprawdzenie szczelnosci siatki
    bm = bmesh.new()
    bm.from_mesh(body.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-4)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    nm = [e for e in bm.edges if not e.is_manifold]
    bm.to_mesh(body.data)
    bm.free()
    nad = (z_dno - mh - z_tunel1) if rodzaj == "rzep" else (z_dno - mh - z_spod)
    dims = tuple(round(d, 2) for d in body.dimensions)
    print(f"[{wariant}] wymiary {dims} mm, krawedzie non-manifold: {len(nm)}, "
          f"material pod magnesem: {nad:.2f} mm, wysokosc z wlozonym stickiem: {z_dno + DEV_H:.1f} mm")
    return body, len(nm)


def main():
    os.makedirs(OUT, exist_ok=True)
    bad = 0
    for wariant in WARIANTY:
        reset_scene()
        body, n = build(wariant)
        bad += n
        bpy.ops.object.select_all(action="DESELECT")
        body.select_set(True)
        bpy.context.view_layer.objects.active = body
        stl = os.path.join(OUT, f"liftup_sticks3_{wariant}.stl")
        bpy.ops.wm.stl_export(filepath=stl, export_selected_objects=True, global_scale=1.0)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, f"liftup_sticks3_{wariant}.blend"))
        print("zapisano", stl)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
