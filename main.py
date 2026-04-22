import sys
import os
import subprocess
from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QFormLayout,
    QLineEdit, QPushButton, QMessageBox, QGroupBox, QLabel, QCheckBox,
)
from PyQt5.QtCore import Qt


class PVCGeneratorApp(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PVC Frame Generator for Blender")
        self.resize(460, 600)
        self.initUI()

    def initUI(self):
        layout = QVBoxLayout()
        layout.setSpacing(8)

        # ── Blender path ─────────────────────────────────────────────────
        grp = QGroupBox("Blender Configuration")
        frm = QFormLayout()
        self.input_blender = QLineEdit("blender")
        frm.addRow("Blender Path:", self.input_blender)
        grp.setLayout(frm)
        layout.addWidget(grp)

        # ── Global settings ───────────────────────────────────────────────
        grp = QGroupBox("Global Settings")
        frm = QFormLayout()
        self.input_diameter = QLineEdit("0.5")
        self.input_width    = QLineEdit("36.0")
        frm.addRow("Pipe Diameter (inches):", self.input_diameter)
        frm.addRow("Common Width (cm):",      self.input_width)
        grp.setLayout(frm)
        layout.addWidget(grp)

        # ── Simple dimensions ─────────────────────────────────────────────
        grp = QGroupBox("Dimensions  (outer edge measurements)")
        frm = QFormLayout()
        self.input_total_height = QLineEdit("80.0")
        self.input_total_length = QLineEdit("110.0")
        frm.addRow("Height — mid section (cm):", self.input_total_height)
        frm.addRow("Total Length (cm):",          self.input_total_length)
        grp.setLayout(frm)
        layout.addWidget(grp)

        # ── Advanced options checkbox ─────────────────────────────────────
        self.chk_advanced = QCheckBox("Advanced Options  (override individual sections)")
        layout.addWidget(self.chk_advanced)

        # ── Advanced group (hidden by default) ────────────────────────────
        self.adv_grp = QGroupBox("Advanced Overrides")
        adv_frm = QFormLayout()
        self.input_l1 = QLineEdit(); self.input_h1 = QLineEdit()
        self.input_l2 = QLineEdit(); self.input_h2 = QLineEdit()
        self.input_l3 = QLineEdit(); self.input_h3 = QLineEdit()
        adv_frm.addRow("Sec 1 — Length (cm):", self.input_l1)
        adv_frm.addRow("Sec 1 — Height (cm):", self.input_h1)
        adv_frm.addRow("Sec 2 — Length (cm):", self.input_l2)
        adv_frm.addRow("Sec 2 — Height (cm):", self.input_h2)
        adv_frm.addRow("Sec 3 — Length (cm):", self.input_l3)
        adv_frm.addRow("Sec 3 — Height (cm):", self.input_h3)
        self.adv_grp.setLayout(adv_frm)
        self.adv_grp.setVisible(False)
        layout.addWidget(self.adv_grp)

        # ── Info readout ──────────────────────────────────────────────────
        info_grp = QGroupBox("Info")
        info_layout = QVBoxLayout()
        self.lbl_total = QLabel("—")
        self.lbl_total.setAlignment(Qt.AlignLeft)
        info_layout.addWidget(self.lbl_total)
        info_grp.setLayout(info_layout)
        layout.addWidget(info_grp)

        # ── Judge reference ───────────────────────────────────────────────
        ref_grp = QGroupBox("Judge Reference")
        ref_layout = QFormLayout()
        self.input_correct = QLineEdit("0.0")
        ref_layout.addRow("Correct Length (cm):", self.input_correct)
        self.lbl_scale     = QLabel("Scale Factor:  —")
        self.lbl_scaled_h2 = QLabel("Scaled H2:     —")
        ref_layout.addRow(self.lbl_scale)
        ref_layout.addRow(self.lbl_scaled_h2)
        ref_grp.setLayout(ref_layout)
        layout.addWidget(ref_grp)

        # ── Wire up signals ───────────────────────────────────────────────
        for field in [self.input_diameter, self.input_total_height,
                      self.input_total_length, self.input_correct]:
            field.textChanged.connect(self.update_info)
        for field in [self.input_l1, self.input_h1, self.input_l2,
                      self.input_h2, self.input_l3, self.input_h3]:
            field.textChanged.connect(self.update_info)
        self.chk_advanced.stateChanged.connect(self._toggle_advanced)

        # ── Generate button ───────────────────────────────────────────────
        self.btn = QPushButton("Generate and Open in Blender")
        self.btn.setStyleSheet(
            "background-color: #e28743; color: white; padding: 12px;"
            "font-weight: bold; font-size: 14px;"
        )
        self.btn.clicked.connect(self.generate)
        layout.addWidget(self.btn)

        self.setLayout(layout)
        self.update_info()

    def _toggle_advanced(self, state):
        self.adv_grp.setVisible(state == Qt.Checked)
        self.update_info()

    # ── Live info updater ─────────────────────────────────────────────────
    def update_info(self):
        try:
            d     = float(self.input_diameter.text())
            h_in  = float(self.input_total_height.text())
            l_in  = float(self.input_total_length.text())
            correct = float(self.input_correct.text())

            pipe_diam_cm = d * 2.54
            h2 = h_in  - pipe_diam_cm
            h1 = h2 * (3.0 / 5.0)
            h3 = h2 * (2.0 / 5.0)
            l_tot = l_in - pipe_diam_cm
            l1 = l_tot * (4.0 / 9.0)
            l2 = l_tot * (2.0 / 9.0)
            l3 = l_tot * (3.0 / 9.0)

            # sync advanced fields (block signals to avoid re-entry)
            if self.chk_advanced.isChecked():
                for field, val in [(self.input_l1, l1), (self.input_h1, h1),
                                   (self.input_l2, l2), (self.input_h2, h2),
                                   (self.input_l3, l3), (self.input_h3, h3)]:
                    field.blockSignals(True)
                    field.setText(f"{val:.2f}")
                    field.blockSignals(False)

            self.lbl_total.setText(
                f"H2={h_in:.1f}cm  Total L={l_in:.1f}cm\n"
                f"Skeleton: H1={h1:.1f} H2={h2:.1f} H3={h3:.1f}\n"
                f"          L1={l1:.1f} L2={l2:.1f} L3={l3:.1f}"
            )

            if correct > 0.0 and l_tot > 0.0:
                scale     = correct / l_tot
                scaled_h2 = h2 * scale
                self.lbl_scale.setText(f"Scale Factor:  {scale:.4f}")
                self.lbl_scaled_h2.setText(f"Scaled H2:     {scaled_h2:.2f} cm")
            else:
                self.lbl_scale.setText("Scale Factor:  —")
                self.lbl_scaled_h2.setText("Scaled H2:     —")
        except ValueError:
            pass

    # ── Script generation & launch ────────────────────────────────────────
    def generate(self):
        try:
            blender = self.input_blender.text().strip()
            d       = float(self.input_diameter.text())
            w       = float(self.input_width.text())
            correct = float(self.input_correct.text())

            pipe_diam_cm = d * 2.54

            if self.chk_advanced.isChecked():
                l1 = float(self.input_l1.text()); h1 = float(self.input_h1.text())
                l2 = float(self.input_l2.text()); h2 = float(self.input_h2.text())
                l3 = float(self.input_l3.text()); h3 = float(self.input_h3.text())
            else:
                h_in  = float(self.input_total_height.text())
                l_in  = float(self.input_total_length.text())
                h2 = h_in  - pipe_diam_cm
                h1 = h2 * (3.0 / 5.0)
                h3 = h2 * (2.0 / 5.0)
                l_tot = l_in - pipe_diam_cm
                l1 = l_tot * (4.0 / 9.0)
                l2 = l_tot * (2.0 / 9.0)
                l3 = l_tot * (3.0 / 9.0)
        except ValueError:
            QMessageBox.critical(self, "Error", "All fields must be valid numbers.")
            return

        # Build Blender script — register() + auto-generate on launch
        script = f"""import bpy
import bmesh
import math

class PVC_Properties(bpy.types.PropertyGroup):
    pipe_diameter:  bpy.props.FloatProperty(name="Pipe Diameter (in)",  default={d},       min=0.1, max=10.0)
    width:          bpy.props.FloatProperty(name="Common Width (cm)",   default={w},       min=1.0)
    l1:             bpy.props.FloatProperty(name="Sec1 Length (cm)",    default={l1},      min=0.1)
    h1:             bpy.props.FloatProperty(name="Sec1 Height (cm)",    default={h1},      min=0.1)
    l2:             bpy.props.FloatProperty(name="Sec2 Length (cm)",    default={l2},      min=0.1)
    h2:             bpy.props.FloatProperty(name="Sec2 Height (cm)",    default={h2},      min=0.1)
    l3:             bpy.props.FloatProperty(name="Sec3 Length (cm)",    default={l3},      min=0.1)
    h3:             bpy.props.FloatProperty(name="Sec3 Height (cm)",    default={h3},      min=0.1)
    correct_length: bpy.props.FloatProperty(name="Correct Length (cm)", default={correct}, min=0.0)


def build_pvc_mesh(bm, w, l1, h1, l2, h2, l3, h3):
    def add_box(x0, x1, y0, y1, z0, z1):
        v = [
            bm.verts.new((x0,y0,z0)), bm.verts.new((x1,y0,z0)),
            bm.verts.new((x1,y1,z0)), bm.verts.new((x0,y1,z0)),
            bm.verts.new((x0,y0,z1)), bm.verts.new((x1,y0,z1)),
            bm.verts.new((x1,y1,z1)), bm.verts.new((x0,y1,z1)),
        ]
        for a,b in [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]:
            bm.edges.new((v[a], v[b]))
    y = 0.0
    add_box(0,w,y,y+l1, 0,h1); y += l1
    add_box(0,w,y,y+l2, 0,h2); y += l2
    add_box(0,w,y,y+l3, 0,h3)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.0001)


def make_curve(bm, name, col, pipe_r):
    me = bpy.data.meshes.new(name+"_Mesh")
    bm.to_mesh(me)
    obj = bpy.data.objects.new(name, me)
    col.objects.link(obj)
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.convert(target='CURVE')
    c = bpy.context.active_object
    c.name = name
    c.data.dimensions = '3D'
    c.data.fill_mode = 'FULL'
    c.data.bevel_depth = pipe_r
    c.data.bevel_resolution = 6
    return c


def make_mat(name, rgba):
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf: bsdf.inputs["Base Color"].default_value = rgba
    mat.diffuse_color = rgba
    return mat


class OBJECT_OT_GeneratePVC(bpy.types.Operator):
    bl_idname = "object.generate_pvc"
    bl_label  = "Generate PVC Frame"

    def execute(self, context):
        props = context.scene.pvc_props
        CM = 0.01; IN = 0.0254

        cube = bpy.data.objects.get("Cube")
        if cube: bpy.data.objects.remove(cube, do_unlink=True)
        for obj in list(bpy.data.objects):
            if obj.name.startswith(("PVC_","DIM_","REF_")):
                bpy.data.objects.remove(obj, do_unlink=True)

        w  = props.width*CM
        l1 = props.l1*CM; h1 = props.h1*CM
        l2 = props.l2*CM; h2 = props.h2*CM
        l3 = props.l3*CM; h3 = props.h3*CM
        pipe_r = (props.pipe_diameter*IN)/2.0
        total_l = l1+l2+l3

        col = context.collection
        bm = bmesh.new()
        build_pvc_mesh(bm, w, l1, h1, l2, h2, l3, h3)
        main = make_curve(bm, "PVC_Curve", col, pipe_r)
        main.data.materials.clear()
        main.data.materials.append(make_mat("PVC_Grey",(0.5,0.5,0.5,1.0)))

        ref = None
        scale = None
        scaled_h2_cm = None
        if props.correct_length > 0.0:
            scale = props.correct_length / (props.l1+props.l2+props.l3)
            scaled_h2_cm = props.h2*scale
            sl1=l1*scale; sh1=h1*scale
            sl2=l2*scale; sh2=h2*scale
            sl3=l3*scale; sh3=h3*scale
            sw=w*scale; spr=pipe_r*scale
            bm2 = bmesh.new()
            build_pvc_mesh(bm2, sw, sl1, sh1, sl2, sh2, sl3, sh3)
            x_off = w + sw + pipe_r*6
            for v in bm2.verts: v.co.x += x_off
            ref = make_curve(bm2, "REF_Curve", col, spr)
            ref.data.materials.clear()
            ref.data.materials.append(make_mat("PVC_Orange",(1.0,0.45,0.05,1.0)))

        pipe_diam_cm = props.pipe_diameter * 2.54
        font_size = max(total_l, w, h1, h2, h3)*0.06
        gap = font_size*0.6
        cx = w/2
        top_z = max(h1, h2, h3)

        def lbl(name, text, loc):
            bpy.ops.object.text_add(location=loc)
            t = bpy.context.active_object
            t.name=name; t.data.body=text; t.data.size=font_size
            t.data.align_x='CENTER'; t.rotation_euler=(math.pi/2,0,0)
            t.select_set(False)

        lbl("DIM_L1",f"L1={{props.l1:.1f}}cm",(cx,          l1/2,        -gap*2))
        lbl("DIM_L2",f"L2={{props.l2:.1f}}cm",(cx,          l1+l2/2,     -gap*2))
        lbl("DIM_L3",f"L3={{props.l3:.1f}}cm",(cx,          l1+l2+l3/2,  -gap*2))
        lbl("DIM_H1",f"H1={{props.h1+pipe_diam_cm:.1f}}cm",(cx,          l1/2,        h1+gap))
        lbl("DIM_H2",f"H2={{props.h2+pipe_diam_cm:.1f}}cm",(cx,          l1+l2/2,     h2+gap))
        lbl("DIM_H3",f"H3={{props.h3+pipe_diam_cm:.1f}}cm",(cx,          l1+l2+l3/2,  h3+gap))
        lbl("DIM_TOTAL",
            f"Total: {{props.l1+props.l2+props.l3+pipe_diam_cm:.1f}}cm",
            (cx, total_l/2, top_z+gap*3))
        if scale is not None:
            ref_cx = x_off + sw/2
            ref_top_z = max(sh1, sh2, sh3)
            lbl("REF_LABEL",
                f"SCALED  x{{scale:.4f}}",
                (ref_cx, (sl1+sl2+sl3)/2, ref_top_z+gap*3))
            lbl("REF_H1",f"H1={{sh1/CM+pipe_diam_cm:.1f}}cm",(ref_cx, sl1/2,         sh1+gap))
            lbl("REF_H2",f"H2={{sh2/CM+pipe_diam_cm:.1f}}cm",(ref_cx, sl1+sl2/2,     sh2+gap))
            lbl("REF_H3",f"H3={{sh3/CM+pipe_diam_cm:.1f}}cm",(ref_cx, sl1+sl2+sl3/2, sh3+gap))
            lbl("DIM_SCALE",
                f"Correct: {{props.correct_length:.1f}}cm  Scaled H2: {{scaled_h2_cm+pipe_diam_cm:.2f}}cm",
                (ref_cx, (sl1+sl2+sl3)/2, ref_top_z+gap*5))

        bpy.ops.object.select_all(action='DESELECT')
        main.select_set(True)
        context.view_layer.objects.active = main
        for area in bpy.context.screen.areas:
            if area.type == 'VIEW_3D':
                for region in area.regions:
                    if region.type == 'WINDOW':
                        with bpy.context.temp_override(area=area, region=region):
                            bpy.ops.view3d.view_selected()
                        break
        return {{'FINISHED'}}


class VIEW3D_PT_PVCPanel(bpy.types.Panel):
    bl_label="PVC Generator"; bl_idname="VIEW3D_PT_pvc_panel"
    bl_space_type='VIEW_3D'; bl_region_type='UI'; bl_category='PVC Tool'

    def draw(self, context):
        layout = self.layout
        props  = context.scene.pvc_props

        b = layout.box(); b.label(text="Global Settings", icon='SETTINGS')
        b.prop(props,"pipe_diameter"); b.prop(props,"width")
        layout.separator()

        b = layout.box(); b.label(text="Section 1", icon='MESH_CUBE')
        b.prop(props,"l1"); b.prop(props,"h1")
        layout.separator()

        b = layout.box(); b.label(text="Section 2", icon='MESH_CUBE')
        b.prop(props,"l2"); b.prop(props,"h2")
        layout.separator()

        b = layout.box(); b.label(text="Section 3", icon='MESH_CUBE')
        b.prop(props,"l3"); b.prop(props,"h3")
        layout.separator()

        info = layout.box(); info.label(text="Info", icon='INFO')
        total = props.l1+props.l2+props.l3
        info.label(text=f"Total Length:  {{total:.2f}} cm")
        layout.separator()

        ref = layout.box(); ref.label(text="Judge Reference", icon='MODIFIER')
        ref.prop(props,"correct_length")
        if props.correct_length > 0.0 and total > 0.0:
            s = props.correct_length/total
            ref.label(text=f"Scale Factor:  {{s:.4f}}")
            ref.label(text=f"Scaled H2:     {{props.h2*s:.2f}} cm")
            ref.label(text="Orange model placed beside main")
        layout.separator()

        layout.operator("object.generate_pvc", text="Generate / Update Frame", icon='MOD_WIREFRAME')


classes = (PVC_Properties, OBJECT_OT_GeneratePVC, VIEW3D_PT_PVCPanel)

def register():
    for cls in classes: bpy.utils.register_class(cls)
    bpy.types.Scene.pvc_props = bpy.props.PointerProperty(type=PVC_Properties)

def unregister():
    for cls in reversed(classes): bpy.utils.unregister_class(cls)
    del bpy.types.Scene.pvc_props

register()
bpy.ops.object.generate_pvc()
"""

        path = os.path.join(os.getcwd(), "generate_pvc.py")
        with open(path, "w") as f:
            f.write(script)

        try:
            env = os.environ.copy()
            if "LD_LIBRARY_PATH" in env:
                env["LD_LIBRARY_PATH"] = ":".join(
                    p for p in env["LD_LIBRARY_PATH"].split(":") if "MATLAB" not in p
                )
            subprocess.Popen([blender, "--python", path], env=env)
        except FileNotFoundError:
            QMessageBox.critical(
                self, "Blender Not Found",
                f"Could not launch '{blender}'.\n\n"
                "Make sure Blender is in your PATH or paste its full path above."
            )


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = PVCGeneratorApp()
    win.show()
    sys.exit(app.exec_())
