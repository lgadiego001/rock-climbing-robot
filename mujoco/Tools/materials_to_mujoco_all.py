import os
import json
import sys

def json_to_mujoco_materials(json_file, stl_file):
    with open(json_file, "r") as f:
        materials = json.load(f)

    snippets = []
    mesh_name = os.path.splitext(os.path.basename(stl_file))[0]

    for mat in materials:
        name = mat.get("name", "UnnamedMaterial")
        rgba = mat.get("diffuse_color", [0.8, 0.8, 0.8, 1.0])
        specular = mat.get("specular_intensity", 0.5)
        shininess = mat.get("roughness", 0.5)

        snippet = {
            "mesh": mesh_name,
            "file": stl_file,
            "material": name,
            "rgba": rgba,
            "specular": specular,
            "shininess": shininess
        }
        snippets.append(snippet)

    return snippets

def main(export_dir, output_file="all_assets.xml"):
    all_snippets = []

    for file in os.listdir(export_dir):
        if file.endswith("_materials.json"):
            json_path = os.path.join(export_dir, file)
            stl_file = json_path.replace("_materials.json", ".stl")
            snippets = json_to_mujoco_materials(json_path, stl_file)
            all_snippets.extend(snippets)

    # Write one consolidated XML
    with open(os.path.join(export_dir, output_file), "w") as f:
        f.write("<mujoco>\n  <asset>\n")
        for s in all_snippets:
            f.write(f'    <mesh name="{s["mesh"]}" file="{s["file"]}"/>\n')
            f.write(f'    <material name="{s["material"]}" rgba="{s["rgba"][0]} {s["rgba"][1]} {s["rgba"][2]} {s["rgba"][3]}" specular="{s["specular"]}" shininess="{s["shininess"]}"/>\n')
        f.write("  </asset>\n\n")
        for s in all_snippets:
            f.write(f'  <body name="{s["mesh"]}">\n')
            f.write(f'    <geom type="mesh" mesh="{s["mesh"]}" material="{s["material"]}"/>\n')
            f.write("  </body>\n\n")
        f.write("</mujoco>\n")

    print(f"Generated consolidated MuJoCo XML: {os.path.join(export_dir, output_file)}")

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python materials_to_mujoco_all.py <export_dir> [output_file]")
        sys.exit(1)

    export_dir = sys.argv[1]
    output_file = sys.argv[2] if len(sys.argv) > 2 else "all_assets.xml"
    main(export_dir, output_file)
