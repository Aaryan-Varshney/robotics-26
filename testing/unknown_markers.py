import numpy as np
MAD_THRESHOLD = 5

def robust_mean(data: np.array):
    """Calculate mean values from a set of data points, using the median absolute deviation to discard outliers."""
    
    medians = np.median(data, axis=0)
    # calculates the median absolute deviation
    mad = np.median(np.absolute(data - medians), axis=0)

    cleaned_data = []
    for values in data:
        # if any values in a set of values deviate from the median by more than MAD_THRESHOLD times the median absolute
        # deviation, the entire set is discarded
        if np.all(np.absolute(values - medians) <= MAD_THRESHOLD * mad):
            cleaned_data.append(values)

    return np.mean(np.array(cleaned_data), axis=0)

class UnknownMarker:
    def __init__(self, id, orientation_matrix):
        pass

    def update(self):
        pass



