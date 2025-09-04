# Copyright 2022 Addverb Technologies.
import sys
import os
sys.dont_write_bytecode = True
import yaml
import copy
import pickle
import datetime
import numpy as np
from time import time
from fleetFunctionalities.Fleet import ffFleet
from plottingUtils.AnimationUtils import puAnimator
from plottingUtils.MatplotLibUtils import mapPlot
from colorama import Fore, Back, Style

# Read user parameters
with open('config/ParamsStandAlone.yaml', 'r', encoding="utf-8") as f:
    params = yaml.load(f, Loader=yaml.SafeLoader)

# Initialize variables
saveSimulationTime = np.round(params["saveSimulationTime"], 1)
saveSimulationData = params["saveSimulationData"]
replaySimulation = params["replaySimulation"]
replayFileName = "data/" + str(params["replayFileName"])

if "Instance" in replayFileName:
    instanceReplay = True
else:
    instanceReplay = False

saveDataSimulation = []
saveFleetInstance = []
replayCounterLimits = [0, 0, 0]

if replaySimulation == 0:
    # Initialize the fleet with scenario, planner, pick-drop assigner, agents, and robots
    fleet = ffFleet(params = params)
    fleet.ffInitializeScenario()
    if fleet.mNumAgentsInScenario:
        fleet.ffInitializePlanner()
        fleet.ffInitializePickDropAssigner()
        fleet.ffInitializeTheAgents()
        fleet.ffInitializeTheRobots()
    if fleet.mIncorporateFootprint:
        fleet.ffrunFootPrintChecker()
    if fleet.mIncorporateForcedZones:
        fleet.ffLoadForcedZones()
    if fleet.mIncorporateForcedPaths:
        fleet.ffLoadForcedPaths()

else:
    if instanceReplay:
        # Read fleet intance to simulate from
        with open(replayFileName, 'rb') as file:
            fleetInstance = pickle.load(file)
            fleet = fleetInstance.pop(0)
    else:
        # Read simulation data to replay
        with open(replayFileName, 'rb') as file:
            fleetData = pickle.load(file)
            replayCounterLimits = [0, len(fleetData)-2, 5]
        
# Initialize Pygame based animator
if not replaySimulation or instanceReplay:
    animator = puAnimator(width=params["pygameWidth"], height=params["pygameHeight"], 
                            dt=params["simulationDt"], delay=params["pygameDelay"], 
                            numAgents=params["numAgents"], 
                            counterLimits=replayCounterLimits)
else:
    animator = puAnimator(width=params["pygameWidth"], height=params["pygameHeight"], 
                            dt=params["simulationDt"], delay=params["pygameDelay"], 
                            numAgents=fleetData[-1].mNumAgentsInScenario, 
                            counterLimits=replayCounterLimits)
animator.mNodesWithNoSafety = params["nodesWithNoSafety"]
animator.mNodesWithOnlyNormalSafety = params["nodesWithOnlyNormalSafety"]

# Main loop
while animator.mAnimating:

    # Run simulation if pause not pressed
    if not animator.mPause:

        if not replaySimulation or instanceReplay:
            # Run simulation until maximum simulation time
            if fleet.mSimTime <= fleet.mMaxSimTime:
                if fleet.mNumAgentsInScenario:
                    fleet.ffStateMachine()
                    fleet.ffMoveAgents()
                    fleet.ffMoveRobots()

            scene = fleet.mScene
            robotsInField = fleet.mRobotsInField
            agentsInScenario = fleet.mAgentsInScenario
            cyclicNodes = fleet.mCyclicNodes
            commonFlowDict = fleet.mCommonFlowDict
            groupPriorityDict = fleet.mGroupPriorityDict
            latchActivationDict = fleet.mLatchActivationDict
            totalDrops = fleet.mTotalDrops
            simTime = fleet.mSimTime

            if saveSimulationData:
                # Save kill cam
                if len(saveDataSimulation) >= int(saveSimulationTime / fleet.mDt):
                    saveDataSimulation.pop(0)
                saveDataSimulation.append([copy.deepcopy(fleet.mRobotsInField), 
                                        copy.deepcopy(fleet.mAgentsInScenario), 
                                        copy.deepcopy(fleet.mCommonFlowDict), 
                                        copy.deepcopy(fleet.mGroupPriorityDict),
                                        copy.deepcopy(fleet.mTotalDrops),
                                        copy.deepcopy(fleet.mSimTime),
                                        copy.deepcopy(fleet.mLatchActivationDict),
                                        copy.deepcopy(fleet.mCyclicNodes)]) 

                if int(fleet.mSimTime / fleet.mDt) % int(1.2 * saveSimulationTime / fleet.mDt) == 0:
                    saveFleetInstance = [copy.deepcopy(fleet)]

            fleet.mSimTime += fleet.mDt
            # Verbose options
            if fleet.mVerbose == 1:
                print(Fore.MAGENTA + str(time()) + "\t" + "[Simulator]: Simulation time (s): ", np.round(fleet.mSimTime, 4))
        
            if fleet.mConflictResolver != None:
                if fleet.mConflictResolver.mSolutionFeasible == "infeasible": # or fleet.mConflictResolver.mDeadlockAvoided == False:
                    animator.mPause = True

    if replaySimulation and not instanceReplay:
        if len(fleetData) > 1:
            scene = fleetData[-1]
            robotsInField, agentsInScenario, commonFlowDict, \
                groupPriorityDict, totalDrops, simTime, latchActivationDict, \
                    cyclicNodes = fleetData[int(animator.mCounterUser)]

            if len(fleetData) == 1:
                print(Fore.MAGENTA + str(time()) + "\t" + "[Simulator]: End of replay!")
                            
    # Animate simulation
    animator.puAnimate(scene=scene, robots=robotsInField, agents=agentsInScenario, totalDrops=totalDrops, simTime=round(simTime,2), zoneSolutionDict=fleet.mZoneSolutionDict)
# Save simulation data if wanted
if saveDataSimulation:
    if not replaySimulation or instanceReplay:

        # Get user input
        saveSimulation = input(Fore.MAGENTA + str(time()) + "\t" + "[Simulator]: Do you want to save simulation? (Y/N): ")
        if saveSimulation in ("Y", "y"):
            saveDataSimulation.append(fleet.mScene)
            os.makedirs('data', exist_ok=True)
            with open("data/[Simulated]" + params["mapName"] + str(datetime.datetime.now().strftime('%Y-%m-%d %H:%M')) + ".pickle", 'wb') as file:
                pickle.dump(saveDataSimulation, file) 

            with open("data/[Instance]" + params["mapName"] + str(datetime.datetime.now().strftime('%Y-%m-%d %H:%M')) + ".pickle", 'wb') as file:
                pickle.dump(saveFleetInstance, file)