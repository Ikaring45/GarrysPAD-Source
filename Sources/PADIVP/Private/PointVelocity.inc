// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 937 "vphysics/physics_object.cpp"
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
