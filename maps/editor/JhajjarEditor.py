from mapEditor.MapEditorHelperFunctions import *
from plottingUtils.PlottingUtils import *
import matplotlib.pyplot as plt

#file_name_to_be_edited='jhajjar3.json'
file_name_to_be_edited='modified_jhajjar2.json'
node_editor=editor_helper_functions(file_name_to_be_edited)
# editing for jhajjar 3:

## add edges:

for i in range(530,127,-31):
    node_editor.add_edge(mtEdge(name=str(i)+'|'+str(i-31),fromNode=str(i),toNode=str(i-31),isUniDirectional='true'))

## delete edges:
node_editor.del_edge("343","342")
node_editor.del_edge("311","312")
node_editor.del_edge("373","374")
node_editor.del_edge("405","404")
node_editor.del_edge("435","436")
node_editor.del_edge("560","559")
node_editor.del_edge("591","590")
node_editor.del_edge("621","622")
node_editor.del_edge("683","684")
node_editor.del_edge("745","746")
node_editor.del_edge("828","839")
node_editor.del_edge("808","807")
node_editor.del_edge("869","870")
node_editor.flip_edge("931","932")

for i in range(218,224):
    node_editor.flip_edge(str(i),str(i+1))


graph=mtGraph(node_editor.node_data,node_editor.edge_data)

graph.mtPopulateAdjacencyMat(node_editor.node_data,node_editor.edge_data)

# Data to be written
node_editor.write_to_json_file(node_editor.edge_data,node_editor.node_data,file_name_to_be_edited)
