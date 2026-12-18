# One seam as measured on the real steel (after the laser scans), in the cell frame.
string name                       # e.g. "gusset, left"
geometry_msgs/Point[] path        # weld line, start to end, metres
geometry_msgs/Vector3[] wall_a    # surface normals of the two plates along the path (torch angle comes from these)
geometry_msgs/Vector3[] wall_b
float32 gap_mm                    # measured root gap
float32 fit_error_mm              # how far the scan was from the drawing after the part fit
