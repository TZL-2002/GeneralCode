import matplotlib.pyplot as plt
import pandas as pd
import os
import seaborn as sns

sns.set_style("darkgrid")

METHOD_NAMES = [
    'lstm',
    # 'gru',
]

plt.figure(figsize=(8, 5))

for method_name in METHOD_NAMES:
    CSV_PATH = os.path.join(os.path.dirname(__file__), 'data', method_name, f'{method_name}_s0', 'progress.csv')

    progress = pd.read_csv(CSV_PATH, sep=r"\s+", engine="python")

    progress["Epoch"] = pd.to_numeric(progress["Epoch"], errors="coerce")
    progress["LossPowerEst"] = pd.to_numeric(progress["LossPowerEst"], errors="coerce")
    progress = progress.dropna(subset=["Epoch", "LossPowerEst"])

    plt.plot(progress["Epoch"], progress["LossPowerEst"], label=method_name)

plt.xlabel("Epoch")
plt.ylabel("Loss")
plt.title("Epoch vs Training Loss")
plt.legend()
plt.tight_layout()
plt.show()