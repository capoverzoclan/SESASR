
import numpy as np
import matplotlib.pyplot as plt
from math import cos, sin, degrees
import matplotlib as mpl
from pathlib import Path

arrow = u'$\u2191$'

def evaluate_sampling_dist(mu, sigma, n_samples, sample_function, n_bins=100):
    """ 
    Evaluate the sampling distribution by generating samples, 
    computing mean and std dev, and plotting a histogram. 
    """
    samples = []

    for i in range(n_samples):
        samples.append(sample_function(mu, sigma))

    print("%30s : mean = %.3f, std_dev = %.3f" % ("Normal", np.mean(samples), np.std(samples)))

    count, bins, ignored = plt.hist(samples, n_bins)
    # plt.plot(bins, norm(mu, sigma).pdf(bins), linewidth=2, color='r')
    plt.xlim([mu - 5*sigma, mu + 5*sigma])
    plt.title("Normal distribution of samples")
    plt.grid()
    # plt.savefig("velocity_model_gaussian_dist.pdf")
    plt.show()

def sample_velocity_motion_model(x, u, a, dt):
    """ 
    Sample velocity motion model.
    Arguments:
    x -- pose of the robot before moving [x, y, theta]
    u -- velocity reading obtained from the robot [v, w]
    a -- noise parameters of the motion model [a1, a2, a3, a4, a5, a6]
    dt -- time interval of prediction
    """
    v_hat = u[0] + np.random.normal(0, a[0]*u[0]**2 + a[1]*u[1]**2)
    w_hat = u[1] + np.random.normal(0, a[2]*u[0]**2 + a[3]*u[1]**2)
    gamma_hat = np.random.normal(0, a[4]*u[0]**2 + a[5]*u[1]**2)

    if abs(w_hat) < 1e-6:
        w_hat = 1e-6 if w_hat >= 0.0 else -1e-6

    r = v_hat/w_hat
    x_prime = x[0] - r*sin(x[2]) + r*sin(x[2]+w_hat*dt)
    y_prime = x[1] + r*cos(x[2]) - r*cos(x[2]+w_hat*dt)
    theta_prime = x[2] + w_hat*dt + gamma_hat*dt
    theta_prime = (theta_prime + np.pi) % (2 * np.pi) - np.pi

    return np.array([x_prime, y_prime, theta_prime])


def main():
    plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "axes.labelsize": 8,
    "xtick.labelsize": 7,
    "ytick.labelsize": 7,
    "legend.fontsize": 7
    })

    plt.close('all')

    ###### Exercise 1 ########
    n_samples = 500
    dt = 0.5

    x = [2, 4, 0] # initial pose
    u = [1.8, 1] # velocity command (linear and angular)
    a1 = [0.1, 0.1, 0.00001, 0.00001, 0.00001, 0.00001] # noise variance 1
    a11 = [0.00001,  0.00001, 0.1, 0.1,  0.00001,  0.00001]
    a2 = [0.01, 0.01, 0.1, 0.1, 0.1, 0.1] # noise variance 2

    x_prime1 = np.zeros([n_samples, 3])
    x_prime11 = np.zeros([n_samples, 3])
    x_prime2 = np.zeros([n_samples, 3])
    np.random.seed(42)
    for i in range(n_samples):
        x_prime1[i,:] = sample_velocity_motion_model(x, u, a1, dt)
        x_prime11[i,:] = sample_velocity_motion_model(x, u, a11, dt)
        x_prime2[i,:] = sample_velocity_motion_model(x, u, a2, dt)

    plt.figure(figsize=(3.35, 2.8))

    # Initial robot pose
    rotated_marker = mpl.markers.MarkerStyle(marker=arrow)
    rotated_marker._transform = rotated_marker.get_transform().rotate_deg(degrees(x[2])-90)

    plt.scatter(x[0], x[1], marker=rotated_marker,
                s=100, color='black',
                label='Initial pose', zorder=5)

    # Linear uncertainty
    plt.scatter(x_prime1[:,0], x_prime1[:,1],
                s=8, color='#f4a261', alpha=0.28,
                linewidths=0, marker='o',
                label='Linear uncertainty')

    for x_ in x_prime1[::25]:
        rotated_marker = mpl.markers.MarkerStyle(marker=arrow)
        rotated_marker._transform = rotated_marker.get_transform().rotate_deg(degrees(x_[2])-90)
        plt.scatter(x_[0], x_[1], marker=rotated_marker,
                    s=35, color='#bc6c25', alpha=0.9)

    # Angular uncertainty
    plt.scatter(x_prime11[:,0], x_prime11[:,1],
                s=10, color='#56B4E9', alpha=0.5,
                linewidths=0, marker='^',
                label='Angular uncertainty')

    for x_ in x_prime11[::25]:
        rotated_marker = mpl.markers.MarkerStyle(marker=arrow)
        rotated_marker._transform = rotated_marker.get_transform().rotate_deg(degrees(x_[2])-90)
        plt.scatter(x_[0], x_[1], marker=rotated_marker,
                    s=35, color='#1d4ed8', alpha=0.9)

    # Combined uncertainty
    plt.scatter(x_prime2[:,0], x_prime2[:,1],
                s=8, color='#95d5b2', alpha=0.28,
                linewidths=0, marker='s',
                label='Combined uncertainty')

    for x_ in x_prime2[::25]:
        rotated_marker = mpl.markers.MarkerStyle(marker=arrow)
        rotated_marker._transform = rotated_marker.get_transform().rotate_deg(degrees(x_[2])-90)
        plt.scatter(x_[0], x_[1], marker=rotated_marker,
                    s=35, color='#2d6a4f', alpha=0.9)

    # Nominal trajectory without uncertainty
    t = np.linspace(0, dt, 100)
    R = u[0] / u[1]

    x_nom = x[0] - R*np.sin(x[2]) + R*np.sin(x[2]+u[1]*t)
    y_nom = x[1] + R*np.cos(x[2]) - R*np.cos(x[2]+u[1]*t)

    plt.plot(x_nom, y_nom, 'k--', linewidth=1,
             label='Nominal trajectory')

    plt.scatter(x_nom[-1], y_nom[-1],
                marker='*', color='black', s=35, zorder=5)

    # Figure formatting
    plt.xlabel("x [m]")
    plt.ylabel("y [m]")
    plt.xticks(fontsize=8)
    plt.yticks(fontsize=8)
    plt.title("Velocity Motion Model Sampling",
          fontsize=9, fontweight='normal')
    plt.axis('equal')
    plt.grid(alpha=0.2)
    plt.legend(loc='upper left', fontsize=7,
            frameon=True, borderpad=0.3)
    plt.tight_layout()

    output_dir = Path(__file__).resolve().parents[2] / "lab04_data" / "img"

    output_dir.mkdir(parents=True, exist_ok=True)

    plt.savefig(output_dir / "task0_motion_sampling.pdf")
    plt.savefig(output_dir / "task0_motion_sampling.png", dpi=300)

    plt.show()



if __name__ == "__main__":
    main()
