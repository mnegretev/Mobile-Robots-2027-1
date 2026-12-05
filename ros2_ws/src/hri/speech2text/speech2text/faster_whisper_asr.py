import pyaudio
import wave
import numpy
from faster_whisper import WhisperModel
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from std_msgs.msg import String

#
# Parameters for recording audio
#
CHUNK = 1024
FORMAT = pyaudio.paInt16
CHANNELS = 2
RATE = 44100
RECORD_SECONDS = 5
WAVE_OUTPUT_FILENAME = "/dev/shm/recorder_audio.wav"

class FasterWhisperNode(Node):
    def __init__(self):
        super().__init__("faster_whisper_node")
        self.get_logger().info("INITIALIZING FASTER WHISPER NODE")
        self.model_size = "small"
        self.pwr_threshold = 0.4
        self.pub_recognized = self.create_publisher(String, '/sp_rec/recognized', 1)

    def spin(self):
        self.get_logger().info("Creating Faster Whisper model with size " + self.model_size)
        model = WhisperModel(self.model_size, device="cpu", compute_type="int8")
        self.get_logger().info("Whisper model created ")
        self.get_logger().info("Creating pyaudio stream... " + self.model_size)
        p = pyaudio.PyAudio()
        stream = p.open(format=FORMAT, channels=CHANNELS, rate=RATE, input=True, frames_per_buffer=CHUNK)

        self.get_logger().info("Probando captura de audio durante 5 segundos...")

        while rclpy.ok():
            frames = []
            
            self.get_logger().info("Waiting for audio with enough power")
            pwr = 0.0;
            while pwr < self.pwr_threshold and rclpy.ok():
                data = stream.read(CHUNK)
                arr = numpy.frombuffer(data, dtype=numpy.int16)/32768.0
                pwr = numpy.mean(arr**2)

            self.get_logger().info("Audio detected. Starting to record...")
            no_audio_counter = 0
            frames.append(data)
            while no_audio_counter < 40 and rclpy.ok():
                data = stream.read(CHUNK)
                frames.append(data)
                arr = numpy.frombuffer(data, dtype=numpy.int16)/32768.0
                pwr = numpy.mean(arr**2)
                if pwr < self.pwr_threshold:
                    no_audio_counter += 1
                else:
                    no_audio_counter = 0
            self.get_logger().info("Stopping audio recording.")

            wf = wave.open(WAVE_OUTPUT_FILENAME, 'wb')
            wf.setnchannels(CHANNELS)
            wf.setsampwidth(p.get_sample_size(FORMAT))
            wf.setframerate(RATE)
            wf.writeframes(b''.join(frames))
            wf.close()

            segments, info = model.transcribe(WAVE_OUTPUT_FILENAME, beam_size=5, language="es")
            self.get_logger().info("Detected language '%s' with probability %f" % (info.language, info.language_probability))
            for segment in segments:
                self.get_logger().info("[%.2fs -> %.2fs] %s" % (segment.start, segment.end, segment.text))
                self.pub_recognized.publish(String(data=segment.text))
                break
                    
            rclpy.spin_once(self, timeout_sec=0)
            self.get_clock().sleep_for(Duration(seconds=0.005))
            
        stream.stop_stream()
        stream.close()
        p.terminate()


def main(args=None):
    rclpy.init(args=args)
    faster_whisper_node = FasterWhisperNode()
    faster_whisper_node.spin()
    faster_whisper_node.destroy_node()
    rclpy.shutdown()

    
if __name__ == '__main__':
    main()

# import pyaudio
# import numpy as np #Probando la captura de audio con pyaudio y calculando RMS, min, max y desviación estándar

# p = pyaudio.PyAudio()

# devices = [1, 3, 4]

# for device_id in devices:
#     print(f"\nProbando dispositivo {device_id}")

#     stream = p.open(
#         format=pyaudio.paInt16,
#         channels=1,
#         rate=44100,
#         input=True,
#         input_device_index=device_id,
#         frames_per_buffer=1024
#     )

#     print("Habla durante unos segundos...")

#     for i in range(100):
#         data = stream.read(1024, exception_on_overflow=False)
#         audio = np.frombuffer(data, dtype=np.int16)

#         rms = np.sqrt(np.mean((audio / 32768.0) ** 2))

#         print(
#             f"RMS: {rms:.4f} | "
#             f"Min: {audio.min()} | "
#             f"Max: {audio.max()} | "
#             f"Desviación: {audio.std():.2f}"
#         )

#     stream.stop_stream()
#     stream.close()

# p.terminate()