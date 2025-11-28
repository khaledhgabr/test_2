import xml.etree.ElementTree as ET

path="/home/khaled/track_ws/src/leo_sand_gazebo/models/sand_terrain/meshes/Terrain.dae"
tree=ET.parse(path)
root=tree.getroot()

# Find TEXCOORD inputs
inputs = root.findall(".//{*}input[@semantic='TEXCOORD']")
tex_inputs=[(i.get('semantic'), i.get('source')) for i in inputs]

# Show UV sources
sources = {}
for sid in [s[1][1:] for s in tex_inputs]:
    src = root.find(f".//{{*}}source[@id='{sid}']")
    if src is not None:
        fa = src.find("{*}float_array")
        if fa is not None:
            sources[sid]=fa.text[:200]  # preview

print(sources)

