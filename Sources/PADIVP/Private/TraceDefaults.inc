// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 1025 "vphysics/trace.cpp"
class CDefConvexInfo : public IConvexInfo
{
public:
	IConvexInfo *GetPtr() { return this; }

	virtual unsigned int GetContents( int convexGameData ) { return CONTENTS_SOLID; }
};
