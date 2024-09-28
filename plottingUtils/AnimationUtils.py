# Copyright 2022 Addverb Technologies.
import random
import pygame
import copy
import json
import numpy as np
from time import time
from colorama import Fore
from fleetFunctionalities.Fleet import ffAgent
from robotUtilities.Robot import ruRobot
class puAnimator:
    """Class animator contains plottings methods
    """
    def __init__(self, width, height, dt, delay, numAgents, counterLimits):
        self.mAnimating = True
        self.mPause = False
        self.mShowAgentId = True
        self.mShowNodeNames = False
        self.mWidth = width
        self.mHeight = height
        self.mTextFontSize = 16
        self.mCharHeight = self.mTextFontSize
        self.mCharWidth = self.mTextFontSize * 0.6
        self.mMouseX = 0
        self.mMouseY = 0
        self.mMinMapX = 0
        self.mMinMapY = 0
        self.mTotalDrops = 0
        self.mSimTime = 0

        self.mMaxMapX = 0
        self.mMaxMapY = 0
        
        self.mFPkeys = []
         
        self.mOffestMapX = 0
        self.mOffestMapY = self.mHeight

        self.mNumAgents = numAgents
        self.mScale = 1.0
        self.mScaleUser = 0.0
        self.mCounterMin, self.mCounterMax, self.mCounterStep = counterLimits 
        self.mCounterUser = 0
        self.mMousePressed = False

        pygame.init()
        self.mFont = pygame.font.Font('freesansbold.ttf', self.mTextFontSize)
        self.mScreen = pygame.display.set_mode((self.mWidth, self.mHeight), pygame.RESIZABLE)
        self.mClock = pygame.time.Clock()
        self.mColors = []
        for i in range(numAgents):
            self.mColors.append(self.puGenerateRandomColor())

        if dt + delay <= 0:
            raise Exception("Increase delay. delay >= -dt not accepted")
        self.mFps = 1/(dt + delay)
        self.startTime = pygame.time.get_ticks()
        
    def puToPygameUnit(self, unit):
        """Convert meters to pixels

        Args:
            unit (float): value

        Returns:
            int: pixels
        """
        unit = int(unit/(0.038/self.mScale))
        return unit
    
    def puToPygameX(self, x):
        """Convert x position to pixel considering origin and map offest

        Args:
            x (float): x position

        Returns:
            int: pixels
        """
        x = int((x - self.mMinMapX)/(0.038/self.mScale) + self.mOffestMapX)
        return x
        
    def puToPygameY(self, y):
        """Convert y position to pixel considering origin and map offest

        Args:
            y (float): y position

        Returns:
            int: pixels
        """
        y = int(self.mOffestMapY - (y - self.mMinMapY)/(0.038/self.mScale))
        return y

    def puGenerateRandomColor(self):
        """Random color generator

        Returns:
            list: list of colors RGB
        """
        return (random.randint(10, 255), random.randint(10, 255), random.randint(10, 255))

    def puDisplayElapsedTime(self):
        elapsedMS = pygame.time.get_ticks() - self.startTime
        hours = elapsedMS // (1000 * 60 * 60)
        minutes = (elapsedMS // (1000 * 60)) % 60
        seconds = (elapsedMS // 1000) % 60
        timeStr = "{:02d}:{:02d}:{:02d}".format(hours, minutes, seconds)
        return timeStr

    def puTextPlot(self, text, pos, color, font=0):
        """Display a text 

        Args:
            text (string): text to display
            pos (list): position 
            color (list): [text color, background color]
            font (int, optional): Font size. Defaults to 0.
        """
        if font == 0:
            font = self.mTextFontSize
        self.mFont = pygame.font.Font('freesansbold.ttf', font)
        textCore = self.mFont.render(text, True, color[0], color[1])
        textCoreRect = textCore.get_rect()
        textCoreRect.center = (pos[0], pos[1])
        self.mScreen.blit(textCore, textCoreRect)

    def puFleetInfo(self,  mfootPrintLibVis):
        if len(mfootPrintLibVis) != 0:
            if len(self.mFPkeys) == 0:
                self.mFPkeys = list(mfootPrintLibVis.keys())
            violatedPos = mfootPrintLibVis[self.mFPkeys[self.mCounterUser]]
            violatedPosPygameUnit = copy.deepcopy(violatedPos) 

            for i, pos in enumerate(violatedPos[0]):
                for j in range(len(violatedPos[2])):
                    violatedPosPygameUnit[2][j][0] = self.puToPygameX(pos[0] + violatedPos[2][j][0])
                    violatedPosPygameUnit[2][j][1] = self.puToPygameY(pos[1] + violatedPos[2][j][1])
                if i == 0 or i == len(violatedPos[0]) - 1:
                    pygame.draw.polygon(self.mScreen, pygame.Color("blue"), violatedPosPygameUnit[2], 2)

            for i, pos in enumerate(violatedPos[1]):
                for j in range(len(violatedPos[3])):
                    violatedPosPygameUnit[3][j][0] = self.puToPygameX(pos[0] + violatedPos[3][j][0])
                    violatedPosPygameUnit[3][j][1] = self.puToPygameY(pos[1] + violatedPos[3][j][1])
                if i == 0 or i == len(violatedPos[1]) - 1:
                    pygame.draw.polygon(self.mScreen, pygame.Color("red"), violatedPosPygameUnit[3], 2)   
                
    def puUI(self):
        self.puTextPlot("Agents alive: " + str(self.mNumAgents), [self.mWidth/2, 20], [pygame.Color("gray"), pygame.Color("white")])
        if self.mPause:
            self.puTextPlot("Animation Paused", [self.mWidth/2+200, 20], [pygame.Color("white"), pygame.Color("red")])
        else:
            self.puTextPlot("Animation Running", [self.mWidth/2+200, 20], [pygame.Color("white"), pygame.Color("green")])

        self.puTextPlot("Reset View: HOME_KEY | Pause: SPACEBAR | Go back/forward: LEFT_KEY/RIGHT_KEY | Increase/decrease replay fps: UP_KEY/DOWN_KEY | Show Node Names: TAB_KEY", 
                        [900, self.mHeight-20], [pygame.Color("black"), pygame.Color("white")])
        self.puTextPlot("Wall Time: " + self.puDisplayElapsedTime(), [self.mWidth/2+10, 40], [pygame.Color("gray"), pygame.Color("white")])
        self.puTextPlot("Sim Time/Frame: " + str(self.mSimTime), [self.mWidth/2-5, 60], [pygame.Color("gray"), pygame.Color("white")])
        self.puTextPlot("Fastforward increment : " + str(round(self.mCounterStep, 2)), [self.mWidth/2-5, 80], [pygame.Color("gray"), pygame.Color("white")])

    def puDisplayNodeNames(self, scene):
        if self.mShowNodeNames:
            for node in scene.mGraph.mNodeObjectList:            
                self.puTextPlot(str(node.mName), [self.puToPygameX(node.mX), self.puToPygameY(node.mY)], [pygame.Color("gray"), pygame.Color("white")], 10)

    def puMapPlot(self, scene):
        """Display entire map

        Args:
            scene (scScene): scenario being simulated
        """
        self.mMinMapX = scene.mGraph.mMinMapX - 5
        self.mMinMapY = scene.mGraph.mMinMapY - 5  
        
        self.mMaxMapX = scene.mGraph.mMaxMapX + 5
        self.mMaxMapY = scene.mGraph.mMaxMapY + 5

        self.mScale = max(0.05, self.mScaleUser + min((self.mHeight*0.038)/(self.mMaxMapY - self.mMinMapY), 
                                                      (self.mWidth*0.038)/(self.mMaxMapX - self.mMinMapX)))
        
        for node in scene.mGraph.mNodeObjectList:            
            distToCursor = np.sqrt((self.mMouseX - self.puToPygameX(node.mX))**2 + (self.mMouseY - self.puToPygameY(node.mY))**2)
            
            if distToCursor <= self.puToPygameUnit(0.2):
                self.puTextPlot("Node name = " + node.mName, [int(3*self.mWidth/4), int(self.mHeight/4)], [pygame.Color("gray"), pygame.Color("white")])
                self.puTextPlot("Node type = " + node.mType, [int(3*self.mWidth/4), int(self.mHeight/4)+25], [pygame.Color("gray"), pygame.Color("white")])
                self.puTextPlot("Node position = " + str(round(node.mX,2)) + ",  " + str(round(node.mY,2)), [int(3*self.mWidth/4), int(self.mHeight/4)+25], [pygame.Color("gray"), pygame.Color("white")])

            if scene.mPickNodeType in node.mType and all(n in node.mName for n in scene.mPickNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("green"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))                
            elif scene.mDropNodeType in node.mType and all(n in node.mName for n in scene.mDropNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("pink"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mHospitalNodeType in node.mType and all(n in node.mName for n in scene.mHospitalNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("purple"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            elif scene.mWaitNodeType in node.mType and all(n in node.mName for n in scene.mWaitNodeName):
                pygame.draw.circle(self.mScreen, pygame.Color("light blue"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
            else:
                pygame.draw.circle(self.mScreen, pygame.Color("black"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.05), self.puToPygameUnit(0.2))

            if self.mShowNodeNames:
                self.puTextPlot(str(node.mName), [self.puToPygameX(node.mX), self.puToPygameY(node.mY)], [pygame.Color("gray"), pygame.Color("white")], 10)

        for edge in scene.mGraph.mEdgeObjectList:
            fromNodeX = self.puToPygameX(edge.mFromNode.mX)
            fromNodeY = self.puToPygameY(edge.mFromNode.mY)
            toNodeX = self.puToPygameX(edge.mToNode.mX)
            toNodeY = self.puToPygameY(edge.mToNode.mY)
     
            pygame.draw.line(self.mScreen, pygame.Color("gray"), (fromNodeX, fromNodeY), (toNodeX, toNodeY))
            self.puDrawArrow([fromNodeX, fromNodeY], [toNodeX, toNodeY])
        
    def puDrawArrow(self, fromNodePos, toNodePos, color=pygame.Color("black"), width=3):
        fromNodeX, fromNodeY = fromNodePos
        toNodeX, toNodeY = toNodePos
        # Calculate midpoint of the line
        midX = (fromNodeX + toNodeX) // 2
        midY = (fromNodeY + toNodeY) // 2
        
        # Calculate the angle of the line
        angle = np.arctan2(toNodeY - fromNodeY, toNodeX - fromNodeX)
        
        # Draw an arrow at the midpoint of the line
        arrowLength = width
        arrowAngle = np.pi / 4  # Angle of the arrowhead

        # Calculate the points of the arrowhead
        x1 = midX - arrowLength * np.cos(angle - arrowAngle)
        y1 = midY - arrowLength * np.sin(angle - arrowAngle)
        x2 = midX - arrowLength * np.cos(angle + arrowAngle)
        y2 = midY - arrowLength * np.sin(angle + arrowAngle)

        # Draw the arrowhead
        pygame.draw.polygon(self.mScreen, color, [(midX, midY), (x1, y1), (x2, y2)])
    
    def puPrint(self, text, critcal = False):
        print(Fore.LIGHTYELLOW_EX + "[Animator]: \t" + text)
    
    def puCyclicNodes(self, scene, cyclicNodes):
        for i, cycle in enumerate(cyclicNodes):
            cycle = list(cycle)
            for nodeName in cycle:
                index = scene.mGraph.mNodeExistDict[nodeName]
                node = scene.mGraph.mNodeObjectList[index]
                pygame.draw.circle(self.mScreen, self.mColors[i], 
                                   (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.3), 1)
            
    def mtRotationMatrix(self, theta):
        return np.array([[np.cos(theta), -np.sin(theta)], 
                         [np.sin(theta), np.cos(theta)]])
    
    def puDrawLine(self, fromNode, toNode, color, thickness):
        pygame.draw.line(self.mScreen, color, (self.puToPygameX(fromNode.mX), self.puToPygameY(fromNode.mY)), 
                            (self.puToPygameX(toNode.mX), self.puToPygameY(toNode.mY)), self.puToPygameUnit(thickness))
        
    def puDrawRectangle(self, center, length, breadth, yaw, color, notFill):
        surface = pygame.Surface((self.puToPygameUnit(length), 
                                      self.puToPygameUnit(breadth)), 
                                      pygame.SRCALPHA)
        pygame.draw.rect(surface, color, (0, 0, self.puToPygameUnit(length), self.puToPygameUnit(breadth)), int(notFill))
        if notFill is False:
            pygame.draw.rect(surface, pygame.Color("black"), (0, 0, self.puToPygameUnit(length), self.puToPygameUnit(breadth)), 1)
        rotatedSurface = pygame.transform.rotate(surface, np.degrees(yaw))
        rotatedRect = rotatedSurface.get_rect()
        rotatedRect.center = (self.puToPygameX(center[0]), self.puToPygameY(center[1]))
        self.mScreen.blit(rotatedSurface, rotatedRect.topleft)

    def puDrawCross(self, color, node):
        # Length of the cross arms
        crossLength = self.puToPygameUnit(1)
        
        # Coordinates for the center of the cross
        centerX = self.puToPygameX(node.mX)
        centerY = self.puToPygameY(node.mY)
        
        # Draw horizontal line of the cross
        pygame.draw.line(self.mScreen, pygame.Color(color), 
                        (centerX - crossLength*np.cos(np.pi/4), centerY - crossLength*np.sin(np.pi/4)), 
                        (centerX + crossLength*np.cos(np.pi/4), centerY + crossLength*np.sin(np.pi/4)), 2)

        # Draw vertical line of the cross
        pygame.draw.line(self.mScreen, pygame.Color(color), 
                        (centerX - crossLength*np.cos(np.pi/4), centerY + crossLength*np.sin(np.pi/4)), 
                        (centerX + crossLength*np.cos(np.pi/4), centerY - crossLength*np.sin(np.pi/4)), 2)

    def puRobotsAgentsPlot(self, robots, agents):
        """Display robot, robot's reserved path, robot's entire path

        Args:
            robots (list): robots in filed
            agents (list): agents in scenario
        """
        for (robot, agent) in zip(robots, agents):
            # Draw robot rectangle with orientation
            self.puDrawRectangle([robot.mX, robot.mY], robot.mALength, robot.mBLength, robot.mTheta, self.mColors[robot.mId], False)

            # Draw reserved path
            for i in range(0, len(robot.mShortestPath)-1):
                self.puDrawLine(robot.mShortestPath[i], robot.mShortestPath[i+1], self.mColors[robot.mId], 0.2)

            distToCursor = np.sqrt((self.mMouseX - self.puToPygameX(robot.mX))**2 + (self.mMouseY - self.puToPygameY(robot.mY))**2)
            if distToCursor <= self.puToPygameUnit(0.5):
                self.puTextPlot("Type = " + str(robot.mType) + " Goal = " + agent.mShortestPath[-1].mName, 
                                [int(3*self.mWidth/4), int(self.mHeight/4)+50], [pygame.Color("gray"), pygame.Color("white")])
                
                # Draw agent's shortest path
                for i in range(0, len(agent.mShortestPath) - 1):
                    node = agent.mShortestPath[i]
                    nextNode = agent.mShortestPath[i+1]
                    self.puDrawLine(node, nextNode, self.mColors[agent.mId], 0.2)
                    if i == len(agent.mShortestPath) - 2:
                        self.puDrawCross(pygame.Color("red"), nextNode)
                    
                    pygame.draw.circle(self.mScreen, pygame.Color("white"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                self.puToPygameUnit(0.2), self.puToPygameUnit(0.2))
                    pygame.draw.circle(self.mScreen, pygame.Color("black"), (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                                   self.puToPygameUnit(0.2), 1)
    
                for i in range(0, len(agent.mOrientationPath)):
                    node = agent.mShortestPath[i]
                    copyOrientatioNode = copy.deepcopy(agent.mOrientationPath[i])
                    if "Rotation" in copyOrientatioNode:
                        copyOrientatioNode.remove("Rotation")
                    for k in range(0, len(agent.mOrientationPath[i])):
                        if agent.mOrientationPath[i][k] != "Rotation":
                            footprintRotation = np.deg2rad(float(agent.mOrientationPath[i][k]))
                            if agent.mUseExtendedSafetyAtEnd and i == len(agent.mOrientationPath) - 1:
                                offsetX, offsetY = self.mtRotationMatrix(footprintRotation) @ np.array([[0.5*robot.mFrontExtendedSafety-0.5*robot.mRearExtendedSafety], 
                                                                               [-0.5*robot.mLeftExtendedSafety+0.5*robot.mRightExtendedSafety]])
                                self.puDrawRectangle([node.mX+offsetX, node.mY+offsetY], robot.mALength+robot.mFrontExtendedSafety+robot.mRearExtendedSafety, 
                                    robot.mBLength+robot.mLeftExtendedSafety+robot.mRightExtendedSafety, footprintRotation, self.mColors[robot.mId], True)
                            else:
                                offsetX, offsetY = self.mtRotationMatrix(footprintRotation) @ np.array([[0.5*robot.mFrontSafety-0.5*robot.mRearSafety], 
                                                                               [-0.5*robot.mLeftSafety+0.5*robot.mRightSafety]])
                                self.puDrawRectangle([node.mX+offsetX, node.mY+offsetY], robot.mALength+robot.mFrontSafety+robot.mRearSafety, 
                                    robot.mBLength+robot.mLeftSafety+robot.mRightSafety, footprintRotation, self.mColors[robot.mId], True)
                        else:
                            radius = radius = np.sqrt(robot.mALength**2 + robot.mBLength**2)/ 2
                            pygame.draw.circle(self.mScreen, self.mColors[robot.mId], (self.puToPygameX(node.mX), self.puToPygameY(node.mY)), 
                               self.puToPygameUnit(radius), 1)
                        self.puTextPlot(str(copyOrientatioNode), [self.puToPygameX(node.mX), self.puToPygameY(node.mY)], [pygame.Color("black"), pygame.Color("white")], 10)
                            
            
            # Draw robot's rectangle with safety
            # offsetX, offsetY = self.mtRotationMatrix(robot.mTheta) @ np.array([[0.5*robot.mFrontSafety-0.5*robot.mRearSafety], 
            #                                                                    [-0.5*robot.mLeftSafety+0.5*robot.mRightSafety]])
            # self.puDrawRectangle([robot.mX + offsetX, robot.mY + offsetY], robot.mALength+robot.mFrontSafety+robot.mRearSafety, 
            #                      robot.mBLength+robot.mLeftSafety+robot.mRightSafety, robot.mTheta, pygame.Color("black"), True)

            # Draw a circle for heading
            headX, headY = np.array([[robot.mX], [robot.mY]]) + self.mtRotationMatrix(robot.mTheta) @ np.array([[robot.mALength/2], 
                                    [0]]) 
            pygame.draw.circle(self.mScreen, pygame.Color("red"), (self.puToPygameX(headX[0]), self.puToPygameY(headY[0])), 
                            self.puToPygameUnit(0.1), self.puToPygameUnit(0.1))

            if "dropping" in (agent.mBehaviourState, agent.mPreviousBehaviourState) :
                pygame.draw.circle(self.mScreen, pygame.Color("white"), (self.puToPygameX(robot.mX), self.puToPygameY(robot.mY)), 
                                self.puToPygameUnit(0.3), self.puToPygameUnit(0.3))
                pygame.draw.circle(self.mScreen, pygame.Color("red"), (self.puToPygameX(robot.mX), self.puToPygameY(robot.mY)), 
                                self.puToPygameUnit(0.28), self.puToPygameUnit(0.28))
            
            if agent.mBehaviourState == "subgoal":
                self.puTextPlot("HOLD", [self.puToPygameX(robot.mX), self.puToPygameY(robot.mY)], 
                                [pygame.Color("black"), pygame.Color("white")], 8)

           
            self.puTextPlot(str(robot.mId), [self.puToPygameX(robot.mX + 0.3), self.puToPygameY(robot.mY + 0.2)], 
                            [pygame.Color("black"), pygame.Color("white")], 12)

        
                 
    def puAnimate(self, scene, robots, agents, totalDrops=-100, simTime=-100, mfootPrintLibVis=[], cyclicNodes=[]):
        """Main entry of displaying simulation

        Args:
            scene (mScene): scenario being simulated
            robots (list): robots in field
            agents (list): agents in scenario
        """
        self.mTotalDrops =  totalDrops
        self.mSimTime = simTime
        if self.mAnimating:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    self.mAnimating = False

                elif event.type == pygame.MOUSEBUTTONUP:
                    if event.button == 1:  
                        self.mMousePressed = False

                elif event.type == pygame.MOUSEBUTTONDOWN:
                    if event.button == 1:
                        self.mMouseX, self.mMouseY = pygame.mouse.get_pos()
                        self.mMousePressed = True

                    elif event.button == 4:
                        self.mScaleUser += 0.05
                        
                    elif event.button == 5:
                        self.mScaleUser -= 0.05
                        self.mScaleUser = max(0.0, self.mScaleUser)

                elif event.type == pygame.MOUSEMOTION and self.mMousePressed:
                    self.mOffestMapX += event.pos[0] - self.mMouseX
                    self.mOffestMapY += event.pos[1] - self.mMouseY
                    self.mMouseX = event.pos[0]
                    self.mMouseY = event.pos[1]

                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_SPACE:
                        self.mPause = not self.mPause
                    if event.key == pygame.K_TAB:
                        self.mShowNodeNames = not self.mShowNodeNames
                    if event.key == pygame.K_HOME:
                        self.mOffestMapX = 0
                        self.mOffestMapY = self.mHeight
                        self.mScaleUser = 0.0
                    if event.key == pygame.K_UP:
                        self.mCounterStep += 5
                        self.mCounterStep = min(50, self.mCounterStep)
                    if event.key == pygame.K_DOWN:
                        self.mCounterStep -= 5
                        self.mCounterStep = max(1, self.mCounterStep)

            keysPressed = pygame.key.get_pressed()
            if keysPressed[pygame.K_LEFT]:
                self.mCounterUser -= self.mCounterStep
            if keysPressed[pygame.K_RIGHT]:
                self.mCounterUser += self.mCounterStep

            if len(mfootPrintLibVis) == 0:
                if not self.mPause:
                    self.mCounterUser += 1
            self.mCounterUser = max(self.mCounterMin, self.mCounterUser)
            self.mCounterUser = min(self.mCounterMax, self.mCounterUser)
            
                        
            self.mScreen.fill('white')    
            self.puMapPlot(scene)
            self.puUI()
            self.puFleetInfo(mfootPrintLibVis)
            if self.mNumAgents:
                self.puRobotsAgentsPlot(robots, agents)
            self.puDisplayNodeNames(scene)   
            pygame.display.flip()
            self.mClock.tick(self.mFps)
            # pygame.event.pump()
            
        if not self.mAnimating:
            pygame.quit()

    def pyAnimateGrpcLogs(self, params, scene, reservationObj):
        graph = scene.mGraph
        
        rObj = reservationObj[self.mCounterUser]
        robotsInField = []
        agentsInScenario = []
    
        request = rObj["request"]
        reply = rObj["reply"]

        listOfAgentIds = request["id"]
        listOfRobotYaw = request["currentYaw"]
        useExtendedSafetyAtEnd = [False] * len(listOfAgentIds)
        if "useExtendedSafetyAtEnd" in request:
            useExtendedSafetyAtEnd = request["useExtendedSafetyAtEnd"]

        globalShortestPath = [[graph.mNodeObjectList[graph.mNodeExistDict[name]] for name in agentPath["name"]] for agentPath in request["agentPaths"]]
        globalOrientationPathInfo = [[[str(int(value)) if value != -100 else 'Rotation' for value in nodeYaw["value"]] for nodeYaw in orientationPath["nodeYaws"]] for orientationPath in request["agentOrientations"]]
        listOfAgentTypes = request["agentType"]
        reservationIndex = reply["numReservation"] 
        timestamp = str(rObj["timestamp"]).replace('_', ':')
        self.mNumAgents = len(listOfAgentIds)
        

        for i in range(len(listOfAgentIds)):
            agent = ffAgent(listOfAgentIds[i], listOfAgentTypes[i], False)#useExtendedSafetyAtEnd[i])
            robot = ruRobot(listOfAgentIds[i], listOfAgentTypes[i], 
                            params[listOfAgentTypes[i]]["robotDimension"],
                            params[listOfAgentTypes[i]]["robotSafety"],
                            params[listOfAgentTypes[i]]["robotSafety"])#params[listOfAgentTypes[i]]["robotExtendedSafety"])
            
            agent.mShortestPath = globalShortestPath[i]
            agent.mOrientationPath = globalOrientationPathInfo[i]
            agent.ffInitializePos(agent.mShortestPath[0])

            robot.mShortestPath = globalShortestPath[i][:reservationIndex[i]]
            robot.ruInitializePos(robot.mShortestPath[0], np.deg2rad(listOfRobotYaw[i]))

            agentsInScenario.append(agent)
            robotsInField.append(robot)
            
        self.puAnimate(scene, robotsInField, agentsInScenario, -100, timestamp)


            

    