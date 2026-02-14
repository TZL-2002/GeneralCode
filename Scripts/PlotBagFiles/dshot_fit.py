import matplotlib.pyplot as plt
import numpy as np
import seaborn as sns
from convertToPickle import get_data
import os

sns.set_style("whitegrid")

# --- Configurable Parameters ---
abs_file_path = '/home/ziling/Documents/Repos/LabCode/GeneralCode/Scripts/PlotBagFiles/dshot_7500.pickle'
vehicle_id = '122'
voltage_constant = 12.0


# --- Load Data ---
dat, fname = get_data(['script', abs_file_path])
print('Loaded pickle:', fname)

# --- Extract topics ---
# mocap = dat['/mocap_estimator' + vehicle_id]
# est = dat['/estimator' + vehicle_id]

tel = dat['/telemetry' + vehicle_id]
motor_spd = tel['esc_rpm'] * 2 * np.pi / 60.0 / voltage_constant 

start_idx = 800
seg_len = 196
end_idx = start_idx + 6 * seg_len

colors = sns.xkcd_palette(['tomato', 'amber', 'windows blue'])
colors_4 = ['r', 'g', 'b', 'c']

for i in range(4):
    plt.plot(tel['t'][start_idx:end_idx], tel['esc_rpm'][start_idx:end_idx, i], label='motor_spd_' + str(i))
plt.legend()
plt.title('Motor Speeds (Raw Segments)')
plt.xlabel('t (s)')
plt.ylabel('RPM')
plt.show()

dshot_values = np.array([300, 500, 700, 900, 1100, 1300]) + 47  

edge_trim = 20

total_len = motor_spd.shape[0]
assert end_idx <= total_len, f"end_idx={end_idx} 超出数据长度 {total_len}"
assert (end_idx - start_idx) >= len(dshot_values) * seg_len, "时间段总长度不足以切出 9 段"


seg_means_all_motors = []  
mean_spd_per_dshot = []    

for j in range(len(dshot_values)):
    seg_start = start_idx + j * seg_len + edge_trim
    seg_end   = start_idx + (j + 1) * seg_len - edge_trim
    seg_end   = min(seg_end, end_idx)  # 保险截断

    motor_means = [np.nanmean(motor_spd[seg_start:seg_end, i]) for i in range(4)]
    seg_means_all_motors.append(motor_means)

    mean_spd_per_dshot.append(np.mean(motor_means))

seg_means_all_motors = np.array(seg_means_all_motors)  # (9, 4)
mean_spd_per_dshot = np.array(mean_spd_per_dshot)      # (9,)


c_fixed = 48.0

A = np.column_stack([mean_spd_per_dshot**2, mean_spd_per_dshot])
y = dshot_values - c_fixed
ab, *_ = np.linalg.lstsq(A, y, rcond=None)
a, b = ab[0], ab[1]

coef_speed2dshot = np.array([a, b, c_fixed])  
poly_speed2dshot = np.poly1d(coef_speed2dshot) 

plt.figure(figsize=(8, 6))
plt.scatter(mean_spd_per_dshot * voltage_constant, dshot_values, label='segment means (avg of 4 motors)', marker='o')

x_fit_speed = np.linspace(mean_spd_per_dshot.min(), mean_spd_per_dshot.max(), 200)
y_fit_dshot = poly_speed2dshot(x_fit_speed)
plt.plot(x_fit_speed * voltage_constant, y_fit_dshot, label='quadratic fit (speed→dshot, c=48 fixed)', linewidth=2)

plt.xlabel('Motor Speed (RPM)')
plt.ylabel('DShot Value')
plt.title('Quadratic Fit: Speed → DShot (Shared, intercept fixed to 48)')
plt.legend()
plt.grid(True)
plt.show()


dshot_pred = poly_speed2dshot(mean_spd_per_dshot)
residual = dshot_values - dshot_pred
rmse = np.sqrt(np.mean(residual ** 2))

print(
    "Shared quadratic fit (speed→dshot) with fixed intercept c=48:\n"
    f"  dshot ≈ {coef_speed2dshot[0]:.6e} * v^2 + {coef_speed2dshot[1]:.6e} * v + {coef_speed2dshot[2]:.6e}\n"
    f"  RMSE (dshot units): {rmse:.3f}"
)

def speed_to_dshot(v, vmin=None, vmax=None, dmin=0, dmax=2048):
    """
    v: 期望速度(RPM)或数组
    vmin/vmax: 速度裁剪范围；默认用拟合样本范围
    dmin/dmax: dshot 允许输出范围
    """
    if vmin is None:
        vmin = float(mean_spd_per_dshot.min())
    if vmax is None:
        vmax = float(mean_spd_per_dshot.max())
    v = np.clip(v, vmin, vmax)
    d = poly_speed2dshot(v)
    return np.clip(d, dmin, dmax)


print("\nCheck points (mean speed -> predicted dshot vs. true):")
for spd, d_true, d_hat in zip(mean_spd_per_dshot, dshot_values, dshot_pred):
    print(f"  v={(spd * voltage_constant * 60 / 2 / np.pi):.2f} RPM -> d_hat={d_hat:.2f}, d_true={d_true}")