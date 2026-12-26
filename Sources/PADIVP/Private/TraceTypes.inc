// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 143 "vphysics/physics_trace.h"
class ITraceObject
{
public:
	virtual int SupportMap( const Vector &dir, Vector *pOut ) const = 0;
	virtual Vector GetVertByIndex( int index ) const = 0;
	virtual float Radius( void ) const = 0;
};
