#line 108 "vguimatsurface/Clip2D.cpp"
struct CClipTop : Scissor
{
public:
	inline bool Inside( vgui::Vertex_t const& vert )					
	{ 
		return vert.m_Position.y >= g_ScissorRect.top;
	}
	inline float Clip( const Vector2D& one, const Vector2D& two )	
	{ 
		return (g_ScissorRect.top - one.y) / (two.y - one.y);
	}
};

struct CClipLeft : Scissor
{
public:
	inline bool Inside( vgui::Vertex_t const& vert )					
	{ 
		return vert.m_Position.x >= g_ScissorRect.left;
	}
	inline float Clip( const Vector2D& one, const Vector2D& two )	
	{ 
		return (one.x - g_ScissorRect.left) / (one.x - two.x);
	}
};

struct CClipRight : Scissor
{
public:
	inline bool Inside( vgui::Vertex_t const& vert )					
	{
		return vert.m_Position.x < g_ScissorRect.right;
	}
	inline float Clip( const Vector2D& one, const Vector2D& two )	
	{
		return (g_ScissorRect.right - one.x) / (two.x - one.x);
	}
};

struct CClipBottom : Scissor
{
public:
	inline bool Inside( vgui::Vertex_t const& vert )					
	{
		return vert.m_Position.y < g_ScissorRect.bottom;
	}
	inline float Clip( const Vector2D& one, const Vector2D& two )	
	{
		return (one.y - g_ScissorRect.bottom) / (one.y - two.y);
	}
};

template <class Clipper>
static inline void Intersect( const vgui::Vertex_t& start, const vgui::Vertex_t& end, vgui::Vertex_t* pOut, Clipper& clipper )
{
	// Clip to the scissor rectangle
	float t = clipper.Clip( start.m_Position, end.m_Position );
	Vector2DLerp( start.m_Position, end.m_Position, t, pOut->m_Position );
	Vector2DLerp( start.m_TexCoord, end.m_TexCoord, t, pOut->m_TexCoord );
}


//-----------------------------------------------------------------------------
// Clips a line segment to a single plane
//-----------------------------------------------------------------------------
template< class Clipper >
bool ClipLineToPlane( Clipper &clipper, const vgui::Vertex_t *pInVerts, vgui::Vertex_t* pOutVerts )
{
	bool startInside = clipper.Inside( pInVerts[0] );
	bool endInside = clipper.Inside( pInVerts[1] );

	// Cull
	if (!startInside && !endInside)
		return false;

	if (startInside && endInside)
	{
		pOutVerts[0] = pInVerts[0];
		pOutVerts[1] = pInVerts[1];
	}
	else
	{
		int inIndex = startInside ? 0 : 1;
		pOutVerts[inIndex] = pInVerts[inIndex];
		Intersect( pInVerts[0], pInVerts[1], &pOutVerts[1 - inIndex], clipper ); 
	}

	return true;
}


//-----------------------------------------------------------------------------
// Clips a line segment to the current scissor rectangle
//-----------------------------------------------------------------------------
bool ClipLine( const vgui::Vertex_t *pInVerts, vgui::Vertex_t* pOutVerts )
{
	if ( g_bScissor && !g_bFullScreenScissor )
	{
		// Clippers...
		CClipTop top; top.g_ScissorRect = g_ScissorRect;
		CClipBottom bottom; bottom.g_ScissorRect = g_ScissorRect;
		CClipLeft left; left.g_ScissorRect = g_ScissorRect;
		CClipRight right; right.g_ScissorRect = g_ScissorRect;

		// Sutherland-hodgman clip, not particularly efficient but that's ok for now
		vgui::Vertex_t tempVerts[2];
		if (!ClipLineToPlane( top, pInVerts, tempVerts ))
			return false;
		if (!ClipLineToPlane( bottom, tempVerts, pOutVerts ))
			return false;
		if (!ClipLineToPlane( left, pOutVerts, tempVerts ))
			return false;
		if (!ClipLineToPlane( right, tempVerts, pOutVerts ))
			return false;

		return true;
	}
	else
	{
		pOutVerts[0] = pInVerts[0];
		pOutVerts[1] = pInVerts[1];
		return true;
	}
}


//-----------------------------------------------------------------------------
// Methods associated with clipping 2D polygons
//-----------------------------------------------------------------------------
struct ScreenClipState_t
{
	int m_iCurrVert;
	int	m_iTempCount;
	int	m_iClipCount;
	CUtlVector<vgui::Vertex_t>	m_pTempVertices;
	CUtlVector<vgui::Vertex_t*>	m_ppClipVertices[2];
};


template <class Clipper>
static void ScreenClip( ScreenClipState_t& clip, Clipper& clipper )
{
	if (clip.m_iClipCount < 3)
		return;

	// Ye Olde Sutherland-Hodgman clipping algorithm
	int numOutVerts = 0;
	vgui::Vertex_t** pSrcVert = clip.m_ppClipVertices[clip.m_iCurrVert].Base();
	vgui::Vertex_t** pDestVert = clip.m_ppClipVertices[!clip.m_iCurrVert].Base();

	int numVerts = clip.m_iClipCount;
	vgui::Vertex_t* pStart = pSrcVert[numVerts-1];
	bool startInside = clipper.Inside( *pStart );
	for (int i = 0; i < numVerts; ++i)
	{
		vgui::Vertex_t* pEnd = pSrcVert[i];
		bool endInside = clipper.Inside( *pEnd );
		if (endInside)
		{
			if (!startInside)
			{
				// Started outside, ended inside, need to clip the edge
				Assert( clip.m_iTempCount <= clip.m_pTempVertices.Count() ); 

				// Allocate a new clipped vertex 
				pDestVert[numOutVerts] = &clip.m_pTempVertices[clip.m_iTempCount++];

				// Clip the edge to the clip plane
				Intersect( *pStart, *pEnd, pDestVert[numOutVerts], clipper ); 
				++numOutVerts;
			}
			pDestVert[numOutVerts++] = pEnd;
		}
		else
		{
			if (startInside)
			{
				// Started inside, ended outside, need to clip the edge
				Assert( clip.m_iTempCount <= clip.m_pTempVertices.Count() ); 

				// Allocate a new clipped vertex 
				pDestVert[numOutVerts] = &clip.m_pTempVertices[clip.m_iTempCount++];

				// Clip the edge to the clip plane
				Intersect( *pStart, *pEnd, pDestVert[numOutVerts], clipper ); 
				++numOutVerts;
			}
		}
		pStart = pEnd;
		startInside = endInside;
	}

	// Switch source lists
	clip.m_iCurrVert = 1 - clip.m_iCurrVert;
	clip.m_iClipCount = numOutVerts;
}


//-----------------------------------------------------------------------------
// Clips a polygon to the screen area
//-----------------------------------------------------------------------------
int ClipPolygon( ScreenClipState_t& clip, int iCount, vgui::Vertex_t *pVerts, int iTranslateX, int iTranslateY, vgui::Vertex_t ***pppOutVertex ) 
{
	

	// Allocate enough room in the clip state...
	// Having no reallocations during clipping 
	clip.m_pTempVertices.EnsureCount( iCount * 4 );
	clip.m_ppClipVertices[0].EnsureCount( iCount * 4 );
	clip.m_ppClipVertices[1].EnsureCount( iCount * 4 );

	// Copy the initial verts in...
	for (int i = 0; i < iCount; ++i)
	{
		// NOTE: This only works because we EnsuredCount above
		clip.m_pTempVertices[i] = pVerts[i];
		clip.m_pTempVertices[i].m_Position.x += iTranslateX;
		clip.m_pTempVertices[i].m_Position.y += iTranslateY;
		clip.m_ppClipVertices[0][i] = &clip.m_pTempVertices[i];
	}

	if ( !g_bScissor || g_bFullScreenScissor )
	{
		Assert(pppOutVertex);
		*pppOutVertex = clip.m_ppClipVertices[0].Base();
		return iCount;
	}

	clip.m_iClipCount = iCount;
	clip.m_iTempCount = iCount;
	clip.m_iCurrVert = 0;

	// Clippers...
	CClipTop top; top.g_ScissorRect = g_ScissorRect;
	CClipBottom bottom; bottom.g_ScissorRect = g_ScissorRect;
	CClipLeft left; left.g_ScissorRect = g_ScissorRect;
	CClipRight right; right.g_ScissorRect = g_ScissorRect;

	// Sutherland-hodgman clip
	ScreenClip( clip, top );
	ScreenClip( clip, bottom );
	ScreenClip( clip, left );
	ScreenClip( clip, right );

	if (clip.m_iClipCount < 3)
		return 0;

	// Return a pointer to the array of clipped vertices...
	Assert(pppOutVertex);
	*pppOutVertex = clip.m_ppClipVertices[clip.m_iCurrVert].Base();
	return clip.m_iClipCount;
}
