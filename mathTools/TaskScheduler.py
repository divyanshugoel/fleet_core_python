# Copyright 2022 Addverb Technologies.
import random
random.seed(1000)
from time import time
from colorama import Fore, Back

class mtTaskScheduler:
    """Task scheduler optimization
    """
    def __init__(self, pickData, dropData, waitData, hospitalData, uniqueAssignment):
        self.mUniqueAssignment = uniqueAssignment

        self.mListOfPickNodes = pickData
        self.mListOfDropNodes = dropData
        self.mListOfWaitNodes = waitData
        self.mListOfHospitalNodes = hospitalData

        self.mAssignedPickNodes = {}
        self.mAssignedDropNodes = {}
        self.mAssignedWaitNodes = {}
        
        self.mAgentPickDict = {}
        self.mAgentDropDict = {}
        self.mAgentWaitDict = {}

    def mtPrint(self, text, critical = False):
        if not critical:
            print(Fore.CYAN + str(time()) + "\t" + "[Task Scheduler]: " + text)
        else:
            print(Fore.RED + str(time()) + "\t" + "[Task Scheduler]: " + text)

    def mtPickAllocatorFixed(self, agentId):
        """Optimally assign a pick node (for now random)

        Returns:
            mtNode: pick node
        """
        if self.mUniqueAssignment:
            random.seed(agentId)
            agentAtDrop = agentId in self.mAgentDropDict
            agentAtWait = agentId in self.mAgentWaitDict

            if len(self.mListOfPickNodes) > 0:
                # sample pickup node
                sampleNode = random.choice(self.mListOfPickNodes)
                self.mListOfPickNodes.remove(sampleNode)

                # update dict
                self.mAssignedPickNodes[sampleNode.mName] = sampleNode
                self.mAgentPickDict[agentId] = sampleNode.mName
                
                # make wait node occupied by agent available
                if agentAtWait:
                    waitNodeName = self.mAgentWaitDict[agentId]
                    self.mListOfWaitNodes.append(self.mAssignedWaitNodes[waitNodeName])
                    del self.mAgentWaitDict[agentId]
                    del self.mAssignedWaitNodes[waitNodeName]

                # make drop node occupied by agent available
                if agentAtDrop:
                    dropNodeName = self.mAgentDropDict[agentId]
                    self.mListOfDropNodes.append(self.mAssignedDropNodes[dropNodeName])
                    del self.mAgentDropDict[agentId]
                    del self.mAssignedDropNodes[dropNodeName]

                # self.mtPrint("Agent {} assigned pick node {}".format(agentId, sampleNode.mName))

                return sampleNode
            elif not agentAtWait and len(self.mListOfWaitNodes) > 0:
                
                # make drop node occupied by agent available
                if agentAtDrop:
                    dropNodeName = self.mAgentDropDict[agentId]
                    self.mListOfDropNodes.append(self.mAssignedDropNodes[dropNodeName])
                    del self.mAgentDropDict[agentId]
                    del self.mAssignedDropNodes[dropNodeName]
                    
                # sample wait node 
                sampleNode = random.choice(self.mListOfWaitNodes)
                self.mListOfWaitNodes.remove(sampleNode)
            
                # update dict
                self.mAssignedWaitNodes[sampleNode.mName] = sampleNode
                self.mAgentWaitDict[agentId] = sampleNode.mName
            
                # self.mtPrint("Agent {} assigned wait node {}".format(agentId, sampleNode.mName))

                return sampleNode
            else:
                return None
        else:
            # sample pick node
            sampleNode = random.choice(self.mListOfPickNodes)
            # self.mtPrint("Agent {} assigned pick node {}".format(agentId, sampleNode.mName))

            return sampleNode

    def mtDropAllocatorFixed(self, agentId):
        """Optimally assign a drop node (for now random)

        Returns:
            mtNode: drop node
        """
        if self.mUniqueAssignment:
            random.seed(agentId)
            agentAtPick = agentId in self.mAgentPickDict
            agentAtWait = agentId in self.mAgentWaitDict

            if len(self.mListOfDropNodes) > 0:
                # sample drop node
                sampleNode = random.choice(self.mListOfDropNodes)
                self.mListOfDropNodes.remove(sampleNode)
                
                # update dict
                self.mAssignedDropNodes[sampleNode.mName] = sampleNode
                self.mAgentDropDict[agentId] = sampleNode.mName
                
                # make wait node occupied by agent available
                if agentAtWait:
                    waitNodeName = self.mAgentWaitDict[agentId]
                    self.mListOfWaitNodes.append(self.mAssignedWaitNodes[waitNodeName])
                    del self.mAgentWaitDict[agentId]
                    del self.mAssignedWaitNodes[waitNodeName]

                # make pick node occupied by agent available
                if agentAtPick:
                    pickNodeName = self.mAgentPickDict[agentId]
                    self.mListOfPickNodes.append(self.mAssignedPickNodes[pickNodeName])
                    del self.mAgentPickDict[agentId]
                    del self.mAssignedPickNodes[pickNodeName]

                # self.mtPrint("Agent {} assigned drop node {}".format(agentId, sampleNode.mName))

                return sampleNode
            elif not agentAtWait and len(self.mListOfWaitNodes) > 0:

                # make pick node occupied by agent available
                if agentAtPick:
                    pickNodeName = self.mAgentPickDict[agentId]
                    self.mListOfPickNodes.append(self.mAssignedPickNodes[pickNodeName])
                    del self.mAgentPickDict[agentId]
                    del self.mAssignedPickNodes[pickNodeName]

                # sample wait node
                sampleNode = random.choice(self.mListOfWaitNodes)
                self.mListOfWaitNodes.remove(sampleNode)
                
                # update dict
                self.mAssignedWaitNodes[sampleNode.mName] = sampleNode
                self.mAgentWaitDict[agentId] = sampleNode.mName
                
                # self.mtPrint("Agent {} assigned wait node {}".format(agentId, sampleNode.mName))

                return sampleNode
            else:
                return None
        else:
            # sample drop node
            sampleNode = random.choice(self.mListOfDropNodes)
            # self.mtPrint("Agent {} assigned drop node {}".format(agentId, sampleNode.mName))
            
            return sampleNode
        
    def mtHospitalAllocatorFixed(self, agentId):
        """Optimally assign a hospital node (for now random)

        Returns:
            mtNode: drop node
        """
        random.seed(agentId)
        # sample drop node
        sampleNode = random.choice(self.mListOfHospitalNodes)
        # self.mtPrint("Agent {} assigned hospital node {}".format(agentId, sampleNode.mName))
        
        return sampleNode




    



