// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 691 "vphysics/physics_constraint.cpp"
	int revAxisMapHK[3];
	revAxisMapHK[bp->m_axisMap[0]] = 0;
	revAxisMapHK[bp->m_axisMap[1]] = 1;
	revAxisMapHK[bp->m_axisMap[2]] = 2;
	for ( i = 0; i < 3; i++ )
	{
		// remap HL axis to IVP axis
		int ivpAxis = ConvertCoordinateAxisToIVP( i );

		// initialize_from_limited_ball_socket_bp remapped the axes too!  So remap again.
		int hkAxis = revAxisMapHK[ivpAxis];

		const constraint_axislimit_t &axisData = ragdoll.axes[i];
		bp->m_limits[hkAxis].set_motor( DEG2RAD(axisData.angularVelocity), axisData.torque * m_pObjReference->GetMass() );
		bp->m_tau = 1.0f;
	}
