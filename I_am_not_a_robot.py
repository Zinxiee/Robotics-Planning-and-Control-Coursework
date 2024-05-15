import tkinter as tk
from tkinter import messagebox
from PIL import Image, ImageTk
import requests
import io
import tkinter as tk
from tkinter import messagebox
from PIL import Image, ImageTk
import requests
import io

# Create the main window
window = tk.Tk()
window.title("I am not a robot")
window.geometry("400x200")

# Function to play the GIF and display the tick icon
def play_gif():
    # Replace 'gif_url' with the actual URL of the GIF
    # gif_url = "https://www.google.com/url?sa=i&url=https%3A%2F%2Fgifer.com%2Fen%2Fgifs%2Fbuffering&psig=AOvVaw09rnIvN1DD26S6TtMLzC-X&ust=1715891244242000&source=images&cd=vfe&opi=89978449&ved=0CBEQjRxqFwoTCJjNn5S_kIYDFQAAAAAdAAAAABAI"
    gif_url = "https://www.google.com/url?sa=i&url=https%3A%2F%2Fstock.adobe.com%2Fimages%2Fflat-style-loading-wheel-icon-for-progress-indication-buffering-icon-downloading-symbol%2F432180111&psig=AOvVaw1WBK_X2yCHoRMexDOT4c1I&ust=1715891422916000&source=images&cd=vfe&opi=89978449&ved=0CBIQjRxqFwoTCOCc0ue_kIYDFQAAAAAdAAAAABAE"

    try:
        # Download the GIF from the URL
        response = requests.get(gif_url)
        gif_bytes = response.content
        
        # Create a PIL Image object from the GIF bytes
        gif_image = Image.open(io.BytesIO(gif_bytes))
        
        # Create a Tkinter-compatible PhotoImage object from the PIL Image
        gif_photo = ImageTk.PhotoImage(gif_image)
        
        # Create a label to display the GIF
        gif_label = tk.Label(window, image=gif_photo)
        gif_label.image = gif_photo
        gif_label.pack()
        
        # Display the tick icon after a delay (e.g., 3 seconds)
        window.after(3000, display_tick)
    except Exception as e:
        messagebox.showerror("Error", str(e))

# Function to display the tick icon
def display_tick():
    # Replace 'tick_url' with the actual URL of the tick icon
    tick_url = "https://www.google.com/url?sa=i&url=https%3A%2F%2Fwww.rawpixel.com%2Fsearch%2Fgreen%2520tick&psig=AOvVaw2yVGvCC4jNCp5tLrinxOwu&ust=1715891334848000&source=images&cd=vfe&opi=89978449&ved=0CBIQjRxqFwoTCOjlg8a_kIYDFQAAAAAdAAAAABAT"
    
    try:
        # Download the tick icon from the URL
        response = requests.get(tick_url)
        tick_bytes = response.content
        
        # Create a PIL Image object from the tick icon bytes
        tick_image = Image.open(io.BytesIO(tick_bytes))
        
        # Create a Tkinter-compatible PhotoImage object from the PIL Image
        tick_photo = ImageTk.PhotoImage(tick_image)
        
        # Create a label to display the tick icon
        tick_label = tk.Label(window, image=tick_photo)
        tick_label.image = tick_photo
        tick_label.pack()
    except Exception as e:
        messagebox.showerror("Error", str(e))

# Create a label
label = tk.Label(window, text="I am not a robot")
label.pack()

# Create a selection box
selection_box = tk.Checkbutton(window, text="Select me", command=play_gif)
selection_box.pack()

# Start the main loop
window.mainloop()