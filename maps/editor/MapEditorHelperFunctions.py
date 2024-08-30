import json
import sys
from mathTools.NodeGraph import *
class editor_helper_functions:
  def __init__(self,filename):
      f = open(filename)
      data = json.load(f)
      f.close()
      self.edge_data=data["edges"]
      self.node_data=data["nodes"]

  def add_node(self,node):
       node_dict = {"name": node.mName, "path": {"position": {"x": node.x, "y": node.y, "z": 0}},"type":node.type}
       self.node_data.append(node_dict)

  def edit_node_properties(self,node_to_be_edited):
      node_counter = 0
      for node_dicts in self.node_data:
          if node_dicts['name'] == node_to_be_edited.mName:
              index_of_concern = node_counter
              self.node_data[index_of_concern]["name"]: node_to_be_edited.mName
              self.node_data[index_of_concern]["path"]["position"]["x"]=node_to_be_edited.x
              self.node_data[index_of_concern]["path"]["position"]["y"] = node_to_be_edited.y
              self.node_data[index_of_concern]["path"]["position"]["z"] = node_to_be_edited.z
              self.node_data[index_of_concern]["type"]=node_to_be_edited.type
          node_counter=node_counter+1

  def del_node(self,node_name):
      #Find the element:
      node_counter=0
      for node_dicts in self.node_data:
          if node_dicts["name"]==node_name:
              index_of_concern=node_counter
              self.node_data.pop(index_of_concern)
          node_counter=node_counter+1

  def add_edge(self,edge):

      edge_dict={"from": edge.from_node.mName,"isUniDirectional":edge.isUniDirectional,"name":edge.mName,"to":edge.to_node.mName}
      self.edge_data.append(edge_dict)

  def del_edge(self,from_node_name,to_node_name):
      # construct the edge name:
      edge_name=from_node_name+'|'+to_node_name
      # Find the element:
      edge_counter = 0
      for edge_dicts in self.edge_data:
          if edge_dicts['name'] == edge_name:
              index_of_concern = edge_counter
              self.edge_data.pop(index_of_concern)
          edge_counter = edge_counter + 1

  def flip_edge(self,from_node_name,to_node_name):
      edge_name = from_node_name + '|' + to_node_name
      # Find the element:
      edge_counter = 0
      for edge_dicts in self.edge_data:
          if edge_dicts['name'] == edge_name:
              index_of_concern = edge_counter
              print(index_of_concern)
              self.edge_data[index_of_concern]["from"]=to_node_name
              self.edge_data[index_of_concern]["to"]=from_node_name
              self.edge_data[index_of_concern]["name"]=to_node_name + '|' + from_node_name
          edge_counter = edge_counter + 1

  def write_to_json_file(self,edge_data,node_data,file_name_to_be_edited):
      # # Serializing json
      json_object = json.dumps({"edges": edge_data, "nodes": node_data}, indent=4)
      # # Writing to sample.json
      with open("modified_" + file_name_to_be_edited, "w") as outfile:
          outfile.write(json_object)





# print(edge_data)
# # Data to be written
# dictionary = {
#     "name": "sathiyajith",
#     "rollno": 59,
#     "cgpa": 8.6,
#
#     "phonenumber": "9976770500"
# }
#
# # Serializing json
# json_object = json.dumps(edge_data, indent=4)
#
# # Writing to sample.json
# with open("sample.json", "w") as outfile:
#     outfile.write(json_object)