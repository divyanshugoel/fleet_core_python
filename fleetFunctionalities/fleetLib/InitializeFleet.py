# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from fleetFunctionalities.Agent import ffAgent
from robotUtilities.Robot import ruRobot
from scenarioCreation.Scenario import scScenario
from mathTools.PathPlanning import mtPathPlanner
from mathTools.TaskScheduler import mtTaskScheduler
from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck
from time import time
import random
import ast
import os
import json
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet

def ffInitializeScenario(self: 'ffFleet'):
    """Initialize scenario: node list/dict, edge list/dict, start nodes, pick nodes, drop nodes

    Raises:
        Exception: Number of starts will be checked if behaviour has "cherry"
        Exception: Number of goals will be checked if behaviour has "cherry"
    """

    # Create scene instance
    self.mScene = scScenario(mapName=self.mMapName,
                                numAgents=self.mParams["numAgents"],
                                maxSimTime=self.mParams["simulationMaxTime"],
                                dt=round(self.mParams["simulationDt"], 4),
                                startNodeTypeName=self.mParams[self.mMapName]["startNodeTypeName"],
                                pickNodeTypeName=self.mParams[self.mMapName]["pickNodeTypeName"],
                                dropNodeTypeName=self.mParams[self.mMapName]["dropNodeTypeName"],
                                waitNodeTypeName=self.mParams[self.mMapName]["waitNodeTypeName"])
    
    # Populate graph data
    self.mScene.scPopulateGraphDataStructures()
    self.mScene.scPopulateNodeTypes()

    # Either generate randomized start position or take it from the user when agents > 0
    if self.mNumAgentsInScenario:
        if  self.mParams["cherryStartGoal"]:

            # Store user start-goals and check their validity    
            goalNodes = self.mParams[self.mMapName]["cherryGoalNodes"]
            startNodes = self.mParams[self.mMapName]["cherryStartNodes"]

            if len(goalNodes) < self.mNumAgentsInScenario:
                raise Exception("Not enough goals provided")
            if len(startNodes) < self.mNumAgentsInScenario:
                raise Exception("Not enough start provided")
            
            for (startNode, goalNode) in zip(startNodes, goalNodes):
                startNodeIndex = self.mScene.mGraph.mNodeExistDict[startNode]
                goalNodeIndex = self.mScene.mGraph.mNodeExistDict[goalNode]
                self.mCherryStartNodes.append(self.mScene.mGraph.mNodeObjectList[startNodeIndex])
                self.mCherryGoalNodes.append(self.mScene.mGraph.mNodeObjectList[goalNodeIndex])
        else:
            self.mScene.scAssignRandomizedStart()

def ffInitializePlanner(self: 'ffFleet'):
    """Create path planner instance

    Raises:
        Exception: Creation of scene instance will be checked  
    """

    if self.mScene is None:
        raise Exception("Scenario is not defined")
    self.mPathPlanner = mtPathPlanner(self.mScene, self.mParams["yawRotationTolerance"], self.mVerbose)
    

def ffInitializePickDropAssigner(self: 'ffFleet'):    
    """Create pick-drop assigner

    Raises:
        Exception: Creation of scene instance will be checked
    """
    
    if self.mScene is None:
        raise Exception("Scenario is not defined")
    self.mTaskScheduler = mtTaskScheduler(pickData=self.mScene.mListOfPickUpNodes, 
                                            dropData=self.mScene.mListOfDropNodes, 
                                            waitData=self.mScene.mListOfWaitNodes,
                                            hospitalData=self.mScene.mListOfHospitalNodes,
                                            uniqueAssignment=self.mParams["uniqueAssignment"])
    
def ffInitializeTheAgents(self: 'ffFleet'):
    """Agents are initialized 
    """

    # Create number of agent times Agent instances
    for i in range(self.mNumAgentsInScenario):
        agentType = random.choice(self.mRobotTypes)
        self.mAgentsInScenario.append(ffAgent(id=i, agentType=agentType, useExtendedSafetyAtEnd=self.mParams["useExtendedSafetyAtEnd"],
                                                behaviourFlow=self.mParams[agentType]["behaviourFlow"],
                                                waitDurationList=self.mParams[agentType]["waitDuration"]))
        self.mListOfAgentIds.append(i)

    # Assign manual goals if behaviourFlow starts with "cherry"
    for idx, agent in enumerate(self.mAgentsInScenario):
        
        if "cherry" == self.mParams[agent.mType]["behaviourFlow"][0]:
            mStartNode = self.mCherryStartNodes[idx]
        else:    
            startNodeIndex = \
                self.mScene.mGraph.mNodeExistDict[self.mScene.mAgentsInitPos[idx]]
            mStartNode = self.mScene.mGraph.mNodeObjectList[startNodeIndex]
        agent.ffInitializePos(mStartNode)
    
    # Once Agent instances are created, set behaviour state to idle
    for idx, agent in enumerate(self.mAgentsInScenario):
        agent = self.mAgentsInScenario[idx]
        self.mReservedPathIndices.append(1)
        if agent.mInitializedStatus=='Initialized':
            agent.mBehaviourState = "idle"
            
def ffInitializeTheRobots(self: 'ffFleet'):
    """Initialize robots
    """
    
    # For every agent instance, we make robot instance
    for agent in self.mAgentsInScenario:
        robotType = agent.mType
        self.mListOfAgentTypes.append(agent.mType)
        self.mRobotsInField.append(ruRobot(id=agent.mId, 
                                           robotType=robotType,
                                           dimension=self.mParams[robotType]["robotDimension"], 
                                           safety=self.mParams[robotType]["robotSafety"], 
                                           extendedSafety=self.mParams[robotType]["robotExtendedSafety"],
                                            maxLinVel=self.mParams[robotType]["robotMaxLinVel"], 
                                            maxAngVel=self.mParams[robotType]["robotMaxAngVel"], 
                                            goalTolerance=self.mParams[robotType]["robotGoalTolerance"], 
                                            dt=self.mParams["simulationDt"], 
                                            percentDistance=self.mParams[robotType]["robotPercentDistance"]))
        
    # Initialize robot start and goal nodes
    for (agent, robot) in zip(self.mAgentsInScenario, self.mRobotsInField):
        
        # Get agent instance correspoinding to robot instance
        robot.ruInitializePos(agent.mStartNode)            

def ffrunFootPrintChecker(self: 'ffFleet'):
    """Initialize footprint violation checker
    """
    self.mFootPrintViolateChecker = mtFootPrintViolateCheck(
                                    graph=self.mScene.mGraph,
                                    params=self.mParams)
    startTime = time()
    if self.mRunFootPrintChecker:
        # Run checker
        self.mfootPrintLibVis = self.mFootPrintViolateChecker.mtRunShapelyChecker()
        self.mFootPrintViolatedLib = frozenset(self.mfootPrintLibVis.keys())
        self.ffPrint("Footprint lib build and load success: " + str(round(time() - startTime, 2)) + "s")
    else:
        with open(self.mFootPrintLibFile + ".json", 'r') as f:
            data = json.load(f)

            # Convert string keys to tuples
            convertedKeys = (ast.literal_eval(key) for key in data.keys())
            convertedKeysNew = set()
            for key in data.keys():
                self.nwPrint("Entry in json" + key)
                data_tuple = ast.literal_eval(key)
                new_tuple = tuple(item for index, item in enumerate(data_tuple) if index not in {2, 3, 6, 7})
                convertedKeysNew.add(new_tuple)
            
            self.mFootPrintViolatedLib = frozenset(convertedKeys)
            self.mFootPrintViolatedLibNew = frozenset(convertedKeysNew)
            with open('result.json', 'w') as fp:
                json.dump(convertedKeysNew, fp)
            
            self.ffPrint("Footprint lib read and load success" + str(round(time() - startTime, 2)) + "s")
    
    startTime = time()
    if os.path.exists(self.mForceFootPrintFile + ".json"):
        with open(self.mForceFootPrintFile + ".json", 'r') as f:
            data = json.load(f)

            # Convert string keys to tuples
            convertedKeys = (ast.literal_eval(key) for key in data.keys())

            # Store them in a frozenset
            self.mForceFootPrintNodesSet = frozenset(convertedKeys)
            self.ffPrint("Force footprint nodes load success" + str(round(time() - startTime, 2)) + "s")
    
   