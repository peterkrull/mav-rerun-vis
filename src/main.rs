use std::{
    error::Error,
    fmt::Display,
    net::{TcpStream, ToSocketAddrs},
    time::Duration,
};

use mavio::{DefaultDialect as Common, Receiver, io::StdIoReader};
use rerun::{Color, Rgba32, external::glam::{EulerRot, Quat}};

fn main() {
    // Socket address matches the default of mav-vicon-bridge
    task_reader("127.0.0.1:51510").unwrap();
}

/// Receive all incoming MAVLink messages and send them to the logging channel.
fn task_reader<A: ToSocketAddrs + Display>(
    socket_addr: A,
) -> Result<(), Box<dyn Error + Send + Sync + 'static>> {
    let tcp_stream = TcpStream::connect(&socket_addr).expect("Unable to bind to UDP socket");
    println!("[info] Successfully bound to {}", socket_addr);

    let mut recorder = Recorder::new();

    // Since the rotation and position are received separately, we keep this
    // transform around to allow for asyncronous updates.
    let mut transform = rerun::Transform3D::from_translation([0., 0., 0.]);

    let mut async_reader = Receiver::versionless(StdIoReader::new(tcp_stream));

    loop {
        let frame = match async_reader.recv() {
            Ok(frame) => frame,
            Err(error) => {
                println!("[error] Could not read: {:?}", error);
                continue;
            }
        };

        let message = match frame.decode::<Common>() {
            Ok(message) => message,
            Err(error) => {
                println!("[error] Could not decode: {:?}", error);
                continue;
            }
        };

        match &message {
            Common::AttitudeQuaternion(data) => {
                let rec = recorder.at(Duration::from_millis(data.time_boot_ms as u64));
                transform = transform.with_quaternion([data.q2, data.q3, data.q4, data.q1]);
                rec.log("drone", &transform)?;

                let (roll, pitch, yaw) = Quat::from_array([data.q2, data.q3, data.q4, data.q1])
                    .to_euler(rerun::external::glam::EulerRot::ZYX);

                rec.log(
                    "drone/estimate/attitude",
                    &rerun::Scalars::new([roll as f64, pitch as f64, yaw as f64]),
                )?;
            }
            Common::LocalPositionNed(data) => {
                let rec = recorder.at(Duration::from_millis(data.time_boot_ms as u64));
                transform = transform.with_translation([data.x, data.y, data.z]);
                rec.log("drone", &transform)?;

                rec.log(
                    "drone/estimate/position",
                    &rerun::Scalars::new([data.x as f64, data.y as f64, data.z as f64]),
                )?;
                rec.log(
                    "drone/estimate/velocity",
                    &rerun::Scalars::new([data.vx as f64, data.vy as f64, data.vz as f64]),
                )?;
            }
            // NOTE: This is a hacky stand-in to transmit bias estimation data
            Common::LocalPositionNedSystemGlobalOffset(data) => {
                let rec = recorder.at(Duration::from_millis(data.time_boot_ms as u64));
                rec.log(
                    "drone/estimate/bias/accelerometer",
                    &rerun::Scalars::new([data.x as f64, data.y as f64, data.z as f64]),
                )?;
                rec.log(
                    "drone/estimate/bias/gyroscope",
                    &rerun::Scalars::new([data.roll as f64, data.pitch as f64, data.yaw as f64]),
                )?;
            }
            Common::ServoOutputRaw(data) => {
                let rec = recorder.at(Duration::from_micros(data.time_usec as u64));
                rec.log(
                    "drone/motors",
                    &rerun::Scalars::new([
                        data.servo1_raw,
                        data.servo2_raw,
                        data.servo3_raw,
                        data.servo4_raw,
                    ]),
                )?;
            }
            Common::ScaledImu(data) => {
                let rec = recorder.at(Duration::from_millis(data.time_boot_ms as u64));
                rec.log(
                    "drone/measurement/accelerometer",
                    &rerun::Scalars::new([
                        data.xacc as f32 / 1e2,
                        data.yacc as f32 / 1e2,
                        data.zacc as f32 / 1e2,
                    ]),
                )?;
                rec.log(
                    "drone/measurement/gyroscope",
                    &rerun::Scalars::new([
                        data.xgyro as f32 / 1e3,
                        data.ygyro as f32 / 1e3,
                        data.zgyro as f32 / 1e3,
                    ]),
                )?;
            }
            Common::ViconPositionEstimate(data) => {
                let Some(rec) = recorder.rec.as_ref() else {
                    continue
                };

                let transform = rerun::Transform3D::from_translation([data.x, data.y, data.z])
                    .with_quaternion(Quat::from_euler(EulerRot::ZYX, data.yaw, data.pitch, data.roll));
                rec.log("drone_gt", &transform)?;
            }
            _ => (),
        }
    }
}

#[derive(Default)]
struct Recorder {
    prev_device_time: Option<Duration>,
    rec: Option<rerun::RecordingStream>,
}

impl Recorder {
    pub fn new() -> Self {
        Recorder::default()
    }

    /// Set the current device time and obtain the recording stream for logging
    pub fn at(&mut self, time: Duration) -> &mut rerun::RecordingStream {
        // If we receive a timestamp that is more than a second earlier than our
        // previous message, assume the vehicle has been reset and restart
        // the recording accordingly.
        if self.prev_device_time.is_some_and(|prev_time| {
            (time + Duration::from_secs(1))
                .checked_sub(prev_time)
                .is_none()
        }) {
            self.rec = None;
        }
        
        let rec = self.rec.get_or_insert_with(|| {
            let rec = rerun::RecordingStreamBuilder::new("mav-rerun-vis")
            .spawn()
            .expect("Unable to spawn recording stream");
        
            rec.set_time("device-time", time);
    
            // Set global coordinate system to be NED (or forward right down)
            rec.log_static("/", &rerun::ViewCoordinates::FRD()).unwrap();

            let drone = rerun::Asset3D::from_file_path("fpv-drone.gltf").unwrap();

            // Load 3D file for drone visualization
            rec.log("drone", &drone).unwrap();
            rec.log("drone_gt", &drone.with_albedo_factor(Rgba32::from_u32(Color::from_unmultiplied_rgba(100, 200, 100, 255).to_u32()))).unwrap();

            rec
        });

        // Set device time
        rec.set_time("device-time", time);
        self.prev_device_time = Some(time);

        rec
    }
}
