// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 61 "vphysics/physics_object.cpp"
static float AngDragIntegral( float invInertia, float l, float w, float h )
{
	float w2 = w*w;
	float l2 = l*l;
	float h2 = h*h;

	return invInertia * ( (1.f/3.f)*w2*l*l2 + 0.5 * w2*w2*l + l*w2*h2 );
}
