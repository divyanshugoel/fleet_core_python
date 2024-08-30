# Copyright 2022 Addverb Technologies.
import sys
sys.dont_write_bytecode = True
import yaml
import numpy as np
from fleetFunctionalities.Fleet import ffFleet
from plottingUtils.AnimationUtils import puAnimator


# Read user parameters
with open('config/ParamsStandAlone.yaml', 'r', encoding="utf-8") as f:
    params = yaml.load(f, Loader=yaml.SafeLoader)

# Initialize the fleet with scenario, planner, pick-drop assigner, agents, and robots
fleet = ffFleet(params = params)
fleet.ffInitializeScenario()
if fleet.mIncorporateFootprint:
    fleet.mRunFootPrintChecker = True
    fleet.ffrunFootPrintChecker()
# Initialize Pygame based animator
puAnimator = puAnimator(width=params["pygameWidth"], height=params["pygameHeight"], dt=params["simulationDt"], delay=params["pygameDelay"], 
                        numAgents=params["numAgents"], robotDimension=params["robotDimension"], 
                        counterLimits=[0, len(fleet.mFootPrintViolatedLib)-1, 1])

# Main loop
while puAnimator.mAnimating:

    scene = fleet.mScene
    robotsInField = fleet.mRobotsInField
    agentsInScenario = fleet.mAgentsInScenario
    commonFlowDict = fleet.mCommonFlowDict
    groupPriorityDict = fleet.mGroupPriorityDict
    latchActivationDict = fleet.mLatchActivationDict
    footPrintViolatedVis = fleet.mfootPrintLibVis

    # Animate simulation
    puAnimator.puAnimate(scene, robotsInField, 
                                agentsInScenario, 
                                commonFlowDict, 
                                groupPriorityDict, 
                                latchActivationDict,
                                0,
                                0,
                                footPrintViolatedVis)