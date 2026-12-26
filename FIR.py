import numpy as np

class FIRFilter:
    def __init__(self):
        self.b = np.array([
            0.0003, 0.0006, 0.0013, 0.0022, 0.0035,
            0.0052, 0.0075, 0.0103, 0.0136, 0.0173,
            0.0216, 0.0261, 0.0309, 0.0357, 0.0404,
            0.0448, 0.0487, 0.0519, 0.0543, 0.0558,
            0.0563, 0.0558, 0.0543, 0.0519, 0.0487,
            0.0448, 0.0404, 0.0357, 0.0309, 0.0261,
            0.0216, 0.0173, 0.0136, 0.0103, 0.0075,
            0.0052, 0.0035, 0.0022, 0.0013, 0.0006,
            0.0003
        ], dtype=np.float32)

        self.N = len(self.b)
        self.x = np.zeros(self.N, dtype=np.float32)

    def update(self, sample):
        # Shift previous samples
        self.x[1:] = self.x[:-1]

        # Insert newest sample
        self.x[0] = sample

        # Compute FIR output
        return np.dot(self.b, self.x)

class IIRFilter:
    def __init__(self):
        self.alpha = 0.1116
        self.y = 0.0

    def update(self, x):
        self.y = self.alpha * x + (1.0 - self.alpha) * self.y
        return self.y
