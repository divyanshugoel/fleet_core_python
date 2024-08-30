import numpy as np
import json

# Generate node positions
x = np.linspace(0, 10, 10)
y = np.linspace(0, 10, 10)
xx, yy = np.meshgrid(x, y)

# Create a list to store nodes
nodes = []
edges = []

# Populate the nodes list with positions
for i in range(len(x)):
    for j in range(len(y)):
        node = {
            "name": str(i*len(x) + j),  # Unique name for each node
            "pose": {
                "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
                "position": {"x": xx[i, j], "y": yy[i, j], "z": 0.0}
            },
            "type": "none"
        }
        nodes.append(node)

        if j % 2 != 0:
            if i < len(x) - 1:
                edge = {"from": str(i*len(x) + j), "to": str((i+1)*len(x) + j), "name":str(i*len(x) + j)+"|"+str((i+1)*len(x) + j), "isUniDirectional" : 1}
                edges.append(edge)

        
    
# Convert the nodes list to JSON format
json_data = {"nodes": nodes, "edges": edges}

# Write JSON data to a file
with open('newMap.map', 'w') as json_file:
    json.dump(json_data, json_file, indent=4)
