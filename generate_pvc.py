import bpy
import bmesh
import math

class PVC_Properties(bpy.types.PropertyGroup):
    pipe_diameter:  bpy.props.FloatProperty(name="Pipe Diameter (in)",  default=0.5,       min=0.1, max=10.0)
    width:          bpy.props.FloatProperty(name="Common Width (cm)",   default=36.0,       min=1.0)
    l1:             bpy.props.FloatProperty(name="Sec1 Length (cm)",    default=48.324444444444445,      min=0.1)
    h1:             bpy.props.FloatProperty(name="Sec1 Height (cm)",    default=47.238,      min=0.1)
    l2:             bpy.props.FloatProperty(name="Sec2 Length (cm)",    default=24.162222222222223,      min=0.1)
    h2:             bpy.props.FloatProperty(name="Sec2 Height (cm)",    default=78.73,      min=0.1)
    l3:             bpy.props.FloatProperty(name="Sec3 Length (cm)",    default=36.24333333333333,      min=0.1)
    h3:             bpy.props.FloatProperty(name="Sec3 Height (cm)",    default=31.492000000000004,      min=0.1)
    correct_length: bpy.props.FloatProperty(name="Correct Length (cm)", default=0.0, min=0.0)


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

        lbl("DIM_L1",f"L1={props.l1:.1f}cm",(cx,          l1/2,        -gap*2))
        lbl("DIM_L2",f"L2={props.l2:.1f}cm",(cx,          l1+l2/2,     -gap*2))
        lbl("DIM_L3",f"L3={props.l3:.1f}cm",(cx,          l1+l2+l3/2,  -gap*2))
        lbl("DIM_H1",f"H1={props.h1:.1f}cm",(cx,          l1/2,        h1+gap))
        lbl("DIM_H2",f"H2={props.h2:.1f}cm",(cx,          l1+l2/2,     h2+gap))
        lbl("DIM_H3",f"H3={props.h3:.1f}cm",(cx,          l1+l2+l3/2,  h3+gap))
        lbl("DIM_TOTAL",
            f"Total: {props.l1+props.l2+props.l3:.1f}cm",
            (cx, total_l/2, top_z+gap*3))
        if scale is not None:
            ref_cx = x_off + sw/2
            ref_top_z = max(sh1, sh2, sh3)
            lbl("REF_LABEL",
                f"SCALED  x{scale:.4f}",
                (ref_cx, (sl1+sl2+sl3)/2, ref_top_z+gap*3))
            lbl("REF_H1",f"H1={sh1/CM:.1f}cm",(ref_cx, sl1/2,         sh1+gap))
            lbl("REF_H2",f"H2={sh2/CM:.1f}cm",(ref_cx, sl1+sl2/2,     sh2+gap))
            lbl("REF_H3",f"H3={sh3/CM:.1f}cm",(ref_cx, sl1+sl2+sl3/2, sh3+gap))
            lbl("DIM_SCALE",
                f"Correct: {props.correct_length:.1f}cm  Scaled H2: {scaled_h2_cm:.2f}cm",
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
        return {'FINISHED'}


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
        info.label(text=f"Total Length:  {total:.2f} cm")
        layout.separator()

        ref = layout.box(); ref.label(text="Judge Reference", icon='MODIFIER')
        ref.prop(props,"correct_length")
        if props.correct_length > 0.0 and total > 0.0:
            s = props.correct_length/total
            ref.label(text=f"Scale Factor:  {s:.4f}")
            ref.label(text=f"Scaled H2:     {props.h2*s:.2f} cm")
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
