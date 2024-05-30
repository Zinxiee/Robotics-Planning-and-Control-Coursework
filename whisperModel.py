import soundcard as sc   # https://soundcard.readthedocs.io/en/latest/
import numpy
import whisper
import soundfile as sf
from os import path 
from pydub import AudioSegment 
import cv2
from moviepy.editor import *

# cap = cv2.VideoCapture(0)


# recording duration in seconds
duration = 2

# list all speakers
speakers = sc.all_speakers()
default_speaker = sc.default_speaker() #default speaker
# list all microphones:
mics = sc.all_microphones()
default_mic = sc.default_microphone() #default mic

print("default mic: ",default_mic)
mic = sc.get_microphone(default_mic.id)

# record and play back one second of audio:
print("Recording...")
data = default_mic.record(samplerate=48000, numframes=48000 * duration)
data_array = numpy.array(data, dtype=numpy.float32)

# normalized playback
default_speaker.play(data/numpy.max(numpy.abs(data)), samplerate=48000)

# play back audio to check:
with default_mic.recorder(samplerate=48000) as mic, \
    default_speaker.player(samplerate=48000) as sp:
    for _ in range(100):
        data = mic.record(numframes=1024)
        sp.play(data)

# convert wav to mp3
sf.write('output.mp3', data_array, 48000)
audio = AudioSegment.from_wav("output.wav")
audio.export("output.mp3", format="mp3")

video = VideoFileClip("example.mp4")
video.audio.write_audiofile("example.mp3")



# def record_audio(duration):
#     print("Recording started...")
#     audio = sd.rec(int(duration * 44100), samplerate=44100, channels=1)
#     sd.wait()
#     print("Recording finished!")
#     return audio

# duration = 5  # Set the duration of the recording in seconds
# audio = record_audio(duration)
# output_file = "audio.wav"  # Set the output file name
# sf.write(output_file, audio, 44100)
# print("Audio saved as", output_file)

#~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~#


model = whisper.load_model("tiny.en")
result = model.transcribe('output.mp3')
print(result)
print(result["text"])