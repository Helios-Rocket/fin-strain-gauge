import matplotlib.pyplot as plt
import pandas as pd

if __name__ == '__main__': 
    file_name = "fin"

    #for i in range(4): 
    data = pd.read_csv(file_name + str(i+1) + ".csv",  sep=',')
    print(data.columns)
    print(file_name + str(i+1) + ".csv")
    fig, axes = plt.subplots(nrows=1, ncols=2)
    n_timesteps = len(data["Time"])
    timesteps = list(range(n_timesteps))
    axes[0].plot(timesteps, data["Gauge1"])
    axes[0].set_title("Gauge 1")

    axes[1].plot(timesteps, data["Gauge2"])
    axes[1].set_title("Gauge 2")
    plt.show(block=True)
    #fig.savefig("Fin" + str(i+1)+".png")



    