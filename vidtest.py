import numpy as np
import cv2
from moviepy.editor import VideoFileClip

cap = cv2.VideoCapture(0)

cap.set(3,640)
cap.set(4,480)

# Define the codec and create VideoWriter object
fourcc = cv2.VideoWriter_fourcc(*'XVID')
out = cv2.VideoWriter('input.avi',fourcc, 20.0, (640,480))

while(cap.isOpened()):
    ret, frame = cap.read()
    if ret==True:
        frame = cv2.flip(frame,0)

        # write the flipped frame
        out.write(frame)

        cv2.imshow('frame',frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    else:
        break

# Release everything if job is finished
cap.release()
out.release()
cv2.destroyAllWindows()



def convert_avi_to_mp4(input_file, output_file):
    try:
        # Load the AVI file
        clip = VideoFileClip(input_file)
        
        # Write the clip to an MP4 file
        clip.write_videofile(output_file, codec='libx264', audio_codec='aac')

        print(f"Conversion successful! MP4 file saved as: {output_file}")

    except Exception as e:
        print(f"Error: {e}")

if __name__ == "__main__":
    # Replace 'input.avi' with the path to your AVI file
    input_file = 'input.avi'

    # Replace 'output.mp4' with the desired output path for the MP4 file
    output_file = 'output.mp4'

    convert_avi_to_mp4(input_file, output_file)
    
    video = VideoFileClip("output.mp4")
    video.audio.write_audiofile("output.mp3")