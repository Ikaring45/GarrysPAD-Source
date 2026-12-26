// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 1204 "vphysics/physics_vehicle.cpp"
void CVehicleController::CalcEngineTransmission( float flThrottle )
{
	// Automatic Transmission?
	if ( !m_vehicleData.engine.isAutoTransmission )
		return;

	// Calculate the average rotational speed of the vehicle's wheels.
	float flAvgRotSpeed = 0.0;
	for( int iWheel = 0; iWheel < m_wheelCount; ++iWheel )
	{
		float flRotSpeed = fabs( m_pCarSystem->get_wheel_angular_velocity( IVP_POS_WHEEL( iWheel ) ) );
		flAvgRotSpeed += flRotSpeed;
	}
	flAvgRotSpeed *= 0.5f / ( float )IVP_PI / m_wheelCount;
	
	float flEstEngineRPM = flAvgRotSpeed * m_vehicleData.engine.axleRatio * m_vehicleData.engine.gearRatio[m_currentState.gear] * 60;
	
	// Only shift up when going forward (throttling).
	if ( flThrottle > 0.0f )
	{
		// Shift up?, top gear is gearcount-1 (0 based)
		while ( ( flEstEngineRPM > m_vehicleData.engine.shiftUpRPM ) && ( m_currentState.gear < m_vehicleData.engine.gearCount-1 ) )
		{
			m_currentState.gear++;
			flEstEngineRPM = flAvgRotSpeed * m_vehicleData.engine.axleRatio * m_vehicleData.engine.gearRatio[m_currentState.gear] * 60;
		}
	}
	
	// Downshift?
	while ( ( flEstEngineRPM < m_vehicleData.engine.shiftDownRPM ) && ( m_currentState.gear > 0 ) )
	{
		m_currentState.gear--;
		flEstEngineRPM = flAvgRotSpeed * m_vehicleData.engine.axleRatio * m_vehicleData.engine.gearRatio[m_currentState.gear] * 60;
	}

	m_currentState.engineRPM = flEstEngineRPM;
}
