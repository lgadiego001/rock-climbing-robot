import bpy
import os
import sys
import json

def export_object(obj, output_dir, scale_factor=0.1):
    # Duplicate the object so the original is untouched
    temp_obj = obj.copy()
    temp_obj.data = obj.data.copy()
    bpy.context.collection.objects.link(temp_obj)

    # Deselect all
    bpy.ops.object.select_all(action='DESELECT')
    
    # Select and make active the duplicate
    temp_obj.select_set(True)
    bpy.context.view_layer.objects.active = temp_obj
    
    # Apply location and rotation transforms
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=False)
    
    # Scale by factor (default 0.1)
    temp_obj.scale = (scale_factor, scale_factor, scale_factor)
    bpy.ops.object.transform_apply(scale=True)
    
    # --- Export STL (geometry only) ---
    stl_path = os.path.join(output_dir, f"{obj.name}.stl")
    bpy.ops.wm.stl_export(filepath=stl_path, apply_modifiers=True, export_selected_objects=True)
    print(f"Exported STL: {stl_path}")
    
    # --- Export GLTF (geometry + materials) ---
    gltf_path = os.path.join(output_dir, f"{obj.name}.glb")
    bpy.ops.export_scene.gltf(
        filepath=gltf_path,
        export_selected=True,
        export_materials=True,
        export_colors=True
    )
    print(f"Exported GLTF: {gltf_path}")
    
    # --- Export Material Properties to JSON ---
    materials_data = []
    for mat_slot in obj.material_slots:
        mat = mat_slot.material
        if mat:
            mat_info = {
                "name": mat.name,
                "diffuse_color": list(mat.diffuse_color),  # RGBA
                "metallic": getattr(mat, "metallic", None),
                "roughness": getattr(mat, "roughness", None),
                "specular_intensity": getattr(mat, "specular_intensity", None)
            }
            materials_data.append(mat_info)
    
    json_path = os.path.join(output_dir, f"{obj.name}_materials.json")
    with open(json_path, "w") as f:
        json.dump(materials_data, f, indent=4)
    print(f"Exported Materials JSON: {json_path}")
    
    # Remove the temporary object
    bpy.data.objects.remove(temp_obj, do_unlink=True)

def process_collection(collection, output_dir, scale_factor=0.1):
    for obj in collection.objects:
        export_object(obj, output_dir, scale_factor)
    for child in collection.children:
        process_collection(child, output_dir, scale_factor)

def main(blend_file, scale_factor=0.1):
    bpy.ops.wm.open_mainfile(filepath=blend_file)

    output_dir = os.path.join(bpy.path.abspath("//"), "Assets", "Export")
    os.makedirs(output_dir, exist_ok=True)

    for col_name in ["Holds", "Collisions"]:
        if col_name in bpy.data.collections:
            process_collection(bpy.data.collections[col_name], output_dir, scale_factor)

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: blender --background --python export_holds.py -- <blend_file> [scale]")
        sys.exit(1)
    
    blend_file = sys.argv[-2] if len(sys.argv) > 2 else sys.argv[-1]
    scale_factor = float(sys.argv[-1]) if len(sys.argv) > 2 else 0.1
    main(blend_file, scale_factor)
