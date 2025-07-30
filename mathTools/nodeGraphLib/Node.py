# Copyright 2022 Addverb Technologies.
class mtNode:
    """Node definition
    """
    def __init__(self, name, x, y, type, index, linkednodenames, alias):
        self.mName = name
        self.mX = x
        self.mY = y
        self.mType = type
        self.mIndex = index
        self.mHasPredock = False
        self.mLinkedNodeNames = str(linkednodenames).split(',') if linkednodenames is not None else []
        self.mAlias = alias
        self.mInZones = []

