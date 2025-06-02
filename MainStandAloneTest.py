# Copyright 2025 Addverb Technologies.
import sys
import os
sys.dont_write_bytecode = True
import yaml
import copy
import datetime
from time import time
from fleetFunctionalities.Fleet import ffFleet

with open('config/ParamsStandAlone.yaml', 'r', encoding="utf-8") as f:
    params = yaml.load(f, Loader=yaml.SafeLoader)

fleet = ffFleet(params = params)
fleet.ffInitializeScenario()
fleet.ffInitializePlanner()

# Take the start node and the goal node as inputs.
startName = input('Enter start node: ')
goalName = input('Enter goal node: ')

try:
    startIndex = fleet.mScene.mGraph.mNodeExistDict[startName]
except KeyError:
    print(f'{startName} not found in map')

try:
    goalIndex = fleet.mScene.mGraph.mNodeExistDict[goalName]
except KeyError:
    print(f'{goalName} not found in map')

startNode = fleet.mScene.mGraph.mNodeObjectList[startIndex]
goalNode = fleet.mScene.mGraph.mNodeObjectList[goalIndex]

path, orientationPath, success = fleet.mPathPlanner.mtNetworkFlowPlanner(
    startNode, goalNode
)

print([node.mName for node in path])