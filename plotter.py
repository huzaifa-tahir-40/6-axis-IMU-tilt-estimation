import matplotlib.pyplot as plt
from collections import deque

class RealtimePlot:

    def __init__(self,
                 num_signals=1,
                 window_size=250,
                 labels=None,
                 title="Real-Time Plot",
                 xlabel="Samples",
                 ylabel="Value"):

        plt.ion()

        self.window_size = window_size
        self.num_signals = num_signals

        self.fig, self.ax = plt.subplots()
        self.ax.set_title(title)
        self.ax.set_xlabel(xlabel)
        self.ax.set_ylabel(ylabel)
        self.ax.grid(True)

        self.x = deque(maxlen=window_size)
        self.y = [deque(maxlen=window_size) for _ in range(num_signals)]

        if labels is None:
            labels = [f"Signal {i+1}" for i in range(num_signals)]

        self.lines = []

        for label in labels:
            line, = self.ax.plot([], [], label=label)
            self.lines.append(line)

        self.ax.legend()

        self.sample = 0

    def update(self, values):
        self.sample += 1
        self.x.append(self.sample)

        for i in range(self.num_signals):
            self.y[i].append(values[i])
            self.lines[i].set_data(self.x, self.y[i])

        # Moving x-axis
        if self.sample < self.window_size:
            self.ax.set_xlim(0, self.window_size)
        else:
            self.ax.set_xlim(self.sample - self.window_size,
                             self.sample)

        # Autoscale only y-axis
        self.ax.relim()
        self.ax.autoscale_view(scalex=False, scaley=True)

        self.fig.canvas.draw()
        self.fig.canvas.flush_events()

    def close(self):
        plt.ioff()
        plt.show()
