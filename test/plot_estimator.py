import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

tests = ['saa', 'axisangle']

for test in tests:
    estimator_df = pd.read_csv(f'test/{test}_estimator.csv').iloc[:2500, :]
    mocap_df = pd.read_csv(f'test/{test}_mocap.csv').iloc[:2500, :]

    plt.figure()
    plt.subplot(2, 2, 1)
    # plt.plot(estimator_df['time'], estimator_df['mmPose.q_ekf_x'], label='Kalman qx')
    # plt.plot(mocap_df['time'], mocap_df['mmPose.q_measured_x'], label='Mocap qw')
    plt.plot(estimator_df['time'], mocap_df['mmPose.q_measured_x'] - estimator_df['mmPose.q_ekf_x'], label='Error qx')

    plt.legend()

    plt.subplot(2, 2, 2)
    # plt.plot(estimator_df['time'], estimator_df['mmPose.q_ekf_y'], label='Kalman qy')
    # plt.plot(mocap_df['time'], mocap_df['mmPose.q_measured_y'], label='Mocap qw')
    plt.plot(estimator_df['time'], mocap_df['mmPose.q_measured_y'] - estimator_df['mmPose.q_ekf_y'], label='Error qy')
    plt.legend()

    plt.subplot(2, 2, 3)
    # plt.plot(estimator_df['time'], estimator_df['mmPose.q_ekf_z'], label='Kalman qz')
    # plt.plot(mocap_df['time'], mocap_df['mmPose.q_measured_z'], label='Mocap qw')
    plt.plot(estimator_df['time'], mocap_df['mmPose.q_measured_z'] - estimator_df['mmPose.q_ekf_z'], label='Error qz')
    plt.legend()

    plt.subplot(2, 2, 4)
    # plt.plot(estimator_df['time'], estimator_df['mmPose.q_ekf_w'], label='Kalman qw')
    # plt.plot(mocap_df['time'], mocap_df['mmPose.q_measured_w'], label='Mocap qw')
    plt.plot(estimator_df['time'], mocap_df['mmPose.q_measured_w'] - estimator_df['mmPose.q_ekf_w'], label='Error qw')
    plt.legend()

    plt.suptitle(f'Estimator vs Mocap: {test}')

plt.show()