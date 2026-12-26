// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 36 "vphysics/convert.h"
inline void ConvertPositionToIVP( const Vector &in, IVP_U_Float_Point &out )
{
	float tmpZ;

	tmpZ = in[1];

	out.k[0] = HL2IVP(in[0]);
	out.k[1] = -HL2IVP(in[2]);
	out.k[2] = HL2IVP(tmpZ);
}

#line 47 "vphysics/convert.h"
inline void ConvertPositionToIVP( const Vector &in, IVP_U_Point &out )
{
	float tmpZ;

	tmpZ = in[1];

	out.k[0] = HL2IVP(in[0]);
	out.k[1] = -HL2IVP(in[2]);
	out.k[2] = HL2IVP(tmpZ);
}

#line 112 "vphysics/convert.h"
inline void ConvertAngularImpulseToIVP( const AngularImpulse &in, IVP_U_Float_Point &out )
{
	float tmpZ;

	tmpZ = in[1];

	out.k[0] = DEG2RAD(in[0]);
	out.k[1] = -DEG2RAD(in[2]);
	out.k[2] = DEG2RAD(tmpZ);
}

#line 168 "vphysics/convert.h"
inline void ConvertPositionToHL( const IVP_U_Float_Point &point, Vector& out )
{
	float tmpY = IVP2HL(point.k[2]);
	out[2] = -IVP2HL(point.k[1]);
	out[1] = tmpY;
	out[0] = IVP2HL(point.k[0]);
}

#line 207 "vphysics/convert.h"
inline void ConvertAngularImpulseToHL( const IVP_U_Float_Point &point, AngularImpulse &out )
{
	float tmpY = point.k[2];
	out[2] = -RAD2DEG(point.k[1]);
	out[1] = RAD2DEG(tmpY);
	out[0] = RAD2DEG(point.k[0]);
}

#line 785 "vphysics/physics_object.cpp"
void CPhysicsObject::CalculateForceOffset( const Vector &forceVector, const Vector &worldPosition, Vector *centerForce, AngularImpulse *centerTorque ) const
{
	IVP_U_Point pos;
	IVP_U_Float_Point force;

	ConvertPositionToIVP( forceVector, force );
	ConvertPositionToIVP( worldPosition, pos );

	IVP_Core *core = m_pObject->get_core();

	const IVP_U_Matrix *m_world_f_core = core->get_m_world_f_core_PSI();

	IVP_U_Float_Point point_d_ws;
	point_d_ws.subtract(&pos, m_world_f_core->get_position());

	IVP_U_Float_Point cross_point_dir;

	cross_point_dir.calc_cross_product( &point_d_ws, &force);
	m_world_f_core->inline_vimult3( &cross_point_dir, &cross_point_dir);

	ConvertAngularImpulseToHL( cross_point_dir, *centerTorque );
	ConvertForceImpulseToHL( force, *centerForce );
}

#line 809 "vphysics/physics_object.cpp"
void CPhysicsObject::CalculateVelocityOffset( const Vector &forceVector, const Vector &worldPosition, Vector *centerVelocity, AngularImpulse *centerAngularVelocity ) const
{
	IVP_U_Point pos;
	IVP_U_Float_Point force;

	ConvertForceImpulseToIVP( forceVector, force );
	ConvertPositionToIVP( worldPosition, pos );

	IVP_Core *core = m_pObject->get_core();

	const IVP_U_Matrix *m_world_f_core = core->get_m_world_f_core_PSI();

	IVP_U_Float_Point point_d_ws;
	point_d_ws.subtract(&pos, m_world_f_core->get_position());

	IVP_U_Float_Point cross_point_dir;

	cross_point_dir.calc_cross_product( &point_d_ws, &force);
	m_world_f_core->inline_vimult3( &cross_point_dir, &cross_point_dir);

	cross_point_dir.set_pairwise_mult( &cross_point_dir, core->get_inv_rot_inertia());
	ConvertAngularImpulseToHL( cross_point_dir, *centerAngularVelocity );
	force.set_multiple( &force, core->get_inv_mass() );
	ConvertForceImpulseToHL( force, *centerVelocity );
}

#line 931 "vphysics/physics_object.cpp"
void CPhysicsObject::GetVelocityAtPoint( const Vector &worldPosition, Vector *pVelocity ) const
{
	IVP_Core *core = m_pObject->get_core();
	IVP_U_Point pos;
	ConvertPositionToIVP( worldPosition, pos );

	IVP_U_Float_Point rotSpeed;
	rotSpeed.add( &core->rot_speed, &core->rot_speed_change );

	IVP_U_Float_Point av_ws;
	core->get_m_world_f_core_PSI()->vmult3( &rotSpeed, &av_ws);

	IVP_U_Float_Point pos_rel; 	
	pos_rel.subtract( &pos, core->get_position_PSI());
	IVP_U_Float_Point cross;    
	cross.inline_calc_cross_product(&av_ws,&pos_rel);

	IVP_U_Float_Point speed;
	speed.add(&core->speed, &cross);
	speed.add(&core->speed_change);

	ConvertPositionToHL( speed, *pVelocity );
}

#line 46 "vphysics/physics_shadow.cpp"
void ComputeController( IVP_U_Float_Point &currentSpeed, const IVP_U_Float_Point &delta, float maxSpeed, float maxDampSpeed, float scaleDelta, float damping, IVP_U_Float_Point *pOutImpulse = NULL )
{
	if ( currentSpeed.quad_length() < 1e-6 )
	{
		currentSpeed.set_to_zero();
	}

	// scale by timestep
	IVP_U_Float_Point acceleration;
	if ( maxSpeed > 0 )
	{
		acceleration.set_multiple( &delta, scaleDelta );
		float speed = acceleration.real_length();
		if ( speed > maxSpeed )
		{
			speed = maxSpeed / speed;
			acceleration.mult( speed );
		}
	}
	else
	{
		acceleration.set_to_zero();
	}

	IVP_U_Float_Point dampAccel;
	if ( maxDampSpeed > 0 )
	{
		dampAccel.set_multiple( &currentSpeed, -damping );
		float speed = dampAccel.real_length();
		if ( speed > maxDampSpeed )
		{
			speed = maxDampSpeed / speed;
			dampAccel.mult( speed );
		}
	}
	else
	{
		dampAccel.set_to_zero();
	}
	currentSpeed.add( &dampAccel );
	currentSpeed.add( &acceleration );
	if ( pOutImpulse )
	{
		*pOutImpulse = acceleration;
	}
}

#line 750 "vphysics/physics_shadow.cpp"
void QuaternionDiff( const IVP_U_Quat &p, const IVP_U_Quat &q, IVP_U_Quat &qt )
{
	IVP_U_Quat q2;

	// decide if one of the quaternions is backwards
	q2.set_invert_unit_quat( &q );
	qt.set_mult_quat( &q2, &p );
	qt.normize_quat();
}

#line 761 "vphysics/physics_shadow.cpp"
void QuaternionAxisAngle( const IVP_U_Quat &q, Vector &axis, float &angle )
{
	angle = 2 * acos(q.w);
	if ( angle > M_PI )
	{
		angle -= 2*M_PI;
	}

	axis.Init( q.x, q.y, q.z );
	VectorNormalize( axis );
}

