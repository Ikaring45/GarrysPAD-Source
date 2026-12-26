// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 667 "vphysics/physics_constraint.cpp"
	int i;

	// BUGBUG: Handle incorrect clockwise rotations here
	for ( i = 0; i < 3; i++ )
	{
		SetupRagdollAxis( i, ragdoll.axes[i], &ballsocketBP );
	}
	ballsocketBP.m_constrainTranslation = ragdoll.onlyAngularLimits ? false : true;

	// swap the input limits if they are clockwise (angles are counter-clockwise)
	if ( ragdoll.useClockwiseRotations )
	{
		for ( i = 0; i < 3; i++ )
		{
			float tmp = ballsocketBP.m_angular_limits[i].m_min;
			ballsocketBP.m_angular_limits[i].m_min = -ballsocketBP.m_angular_limits[i].m_max;
			ballsocketBP.m_angular_limits[i].m_max = -tmp;
		}
	}
