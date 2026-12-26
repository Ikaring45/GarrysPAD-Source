// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 487 "vphysics/physics_object.cpp"
	m_dragBasis.x = delta.y * delta.z * areaFractions.x;
	m_dragBasis.y = delta.x * delta.z * areaFractions.y;
	m_dragBasis.z = delta.x * delta.y * areaFractions.z;
	m_dragBasis *= GetInvMass();

	const IVP_U_Float_Point *pInvRI = m_pObject->get_core()->get_inv_rot_inertia();

	// This angular basis is the integral of each differential drag area's torque over the whole OBB
	// need half lengths for this integral
	delta *= 0.5;
	// rotation about the x axis
	m_angDragBasis.x = areaFractions.z * AngDragIntegral( pInvRI->k[0], delta.x, delta.y, delta.z ) + areaFractions.y * AngDragIntegral( pInvRI->k[0], delta.x, delta.z, delta.y );
	// rotation about the y axis
	m_angDragBasis.y = areaFractions.z * AngDragIntegral( pInvRI->k[1], delta.y, delta.x, delta.z ) + areaFractions.x * AngDragIntegral( pInvRI->k[1], delta.y, delta.z, delta.x );
	// rotation about the z axis
	m_angDragBasis.z = areaFractions.y * AngDragIntegral( pInvRI->k[2], delta.z, delta.x, delta.y ) + areaFractions.x * AngDragIntegral( pInvRI->k[2], delta.z, delta.y, delta.x );
