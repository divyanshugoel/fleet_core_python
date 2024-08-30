# Copyright 2022 Addverb Technologies.
class mtEdge:
    """Edge definition
    """
    def __init__(self, name, fromNode, toNode, isUniDirectional):
        self.mName = name
        self.mFromNode = fromNode
        self.mToNode = toNode
        self.mIsUniDirectional = isUniDirectional
        