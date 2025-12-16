from numpy import array, pi

motor_constant = 3 / 4

arena_length = 4575 # mm
arena_half_length = arena_length / 2 # mm
m_dist = 0.7625
m2_dist = 2*m_dist

m_length = arena_half_length / 1000 # meter

wall_marker_positions = array([
    [m2_dist, m_length],
    [m_dist, m_length],
    [0.00, m_length],
    [-m_dist, m_length],
    [-m2_dist, m_length],
    [-m_length, -m2_dist],
    [-m_length, -m_dist],
    [-m_length, 0.00],
    [-m_length, m_dist],
    [-m_length, m2_dist],
    [m2_dist, -m_length],
    [m_dist, -m_length],
    [0.00, -m_length],
    [-m_dist, -m_length],
    [-m2_dist, -m_length],
    [m_length, -m2_dist],
    [m_length, -m_dist],
    [m_length, 0.00],
    [m_length, m_dist],
    [m_length, m2_dist],
    ])

wall_marker_ids = list(range(0,20))

zone_boundaries = array([
    [(m_length, m_length), (m_length - 1, m_length - 2)],
    [(-m_length, m_length), (-m_length + 1, m_length - 2)],
    [(-m_length, -m_length), (-m_length + 1, -m_length + 2)],
    [(m_length, -m_length), (m_length - 1, -m_length + 2)],
])

central_height = 0.18 # metres
central_side_length = 1.220 # metres, each side is a square
c_length = central_side_length / 2 # metres, half side length
central_corners = array([[c_length, c_length], [c_length, -c_length], [-c_length, -c_length], [-c_length, c_length]])

acidic_markers = list(range(100,140)) # red
basic_markers = list(range(140,180)) # blue

acidic_sample_positions = array([(1,-1), (-1, -1), (-1,1), (1,1), (0.5, 0), (0, 0.5), (-0.5, 0), (0, -0.5)]) # metres red samples
basic_sample_positions = array([(1, 0), (0, 1), (0, -1), (-1, 0), (0.5, 0.5), (-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5)]) # metres blue samples
