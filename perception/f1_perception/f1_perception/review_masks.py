"""Review a folder of image/mask pairs and save confirmed pairs separately."""
from pathlib import Path
import shutil
import sys
import tkinter as tk
from tkinter import messagebox
from PIL import Image, ImageDraw, ImageTk


class Review:
    def __init__(self, root, directory):
        self.root = root
        self.directory = directory
        self.output = directory.parent / (directory.name + '_reviewed')
        self.files = sorted(directory.glob('*_image.png'))
        if not self.files:
            raise ValueError(f'사진이 없습니다: {directory}')
        self.output.mkdir(exist_ok=True)
        self.index = next((i for i, p in enumerate(self.files)
                           if not (self.output / self.maskname(p)).exists()), 0)
        self.dirty = False
        root.title('테이프 정답 검수 · 확대 보기')
        root.attributes('-zoomed', True)
        self.status = tk.Label(root, font=('Sans', 14))
        self.status.pack()
        panel = tk.Frame(root)
        panel.pack()
        for i, title in enumerate(('① 원본 사진', '② 마스크 겹쳐 보기 · 분홍색 = 테이프')):
            tk.Label(panel, text=title).grid(row=0, column=i)
        self.original = tk.Label(panel)
        self.original.grid(row=1, column=0)
        self.canvas = tk.Canvas(panel, highlightthickness=0)
        self.canvas.grid(row=1, column=1)
        self.item = self.canvas.create_image(0, 0, anchor='nw')
        self.canvas.bind('<Button-1>', self.start)
        self.canvas.bind('<B1-Motion>', self.draw)
        self.mode = tk.IntVar(value=0)
        self.radius = tk.IntVar(value=4)
        bar = tk.Frame(root)
        bar.pack()
        for title, value in [('지우기', 0), ('테이프 칠하기', 255)]:
            tk.Radiobutton(bar, text=title, variable=self.mode, value=value).pack(side='left')
        tk.Scale(bar, from_=1, to=18, variable=self.radius, orient='horizontal',
                 label='붓 반경').pack(side='left')
        for title, fn in [('한 획 취소', self.undo), ('테이프 없음', self.empty),
                          ('이전 장', self.back), ('확인 저장 → 다음 장', self.save)]:
            tk.Button(bar, text=title, command=fn).pack(side='left', padx=3)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.resize_timer = None
        self.load()
        root.bind('<Configure>', self.resized)

    def resized(self, event):
        if event.widget is self.root:
            if self.resize_timer is not None:
                self.root.after_cancel(self.resize_timer)
            self.resize_timer = self.root.after(90, self.fit_images)

    @staticmethod
    def maskname(p):
        return p.name.replace('_image.png', '_mask.png')

    def load(self):
        p = self.files[self.index]
        self.image = Image.open(p).convert('RGB')
        name = self.maskname(p)
        reviewed = self.output / name
        self.mask = Image.open(reviewed if reviewed.exists() else self.directory / name).convert('L')
        self.mask = self.mask.point(lambda x: 255 if x > 127 else 0)
        self.history = []
        self.dirty = False
        self.status.configure(text=f'{self.index+1} / {len(self.files)}     {p.stem}'+
                              ('     검수본' if reviewed.exists() else '     초안'))
        self.fit_images()

    def fit_images(self):
        self.resize_timer = None
        width = self.root.winfo_width()
        height = self.root.winfo_height()
        if width <= 1 or height <= 1:
            width = self.root.winfo_screenwidth() - 90
            height = self.root.winfo_screenheight() - 90
        scale = min(max(1, width - 16) / (2 * self.image.width),
                    max(1, height - 145) / self.image.height)
        self.size = tuple(max(1, round(n * scale)) for n in self.image.size)
        self.photo = ImageTk.PhotoImage(self.image.resize(self.size))
        self.original.configure(image=self.photo)
        self.canvas.configure(width=self.size[0], height=self.size[1])
        self.render()

    def render(self):
        pink = Image.new('RGB', self.image.size, (255, 0, 160))
        overlay = Image.composite(Image.blend(self.image, pink, 0.55), self.image, self.mask)
        self.overlay = ImageTk.PhotoImage(overlay.resize(self.size))
        self.canvas.itemconfigure(self.item, image=self.overlay)

    def remember(self):
        self.history = (self.history + [self.mask.copy()])[-30:]
        self.dirty = True

    def start(self, event):
        self.remember()
        self.previous = None
        self.draw(event)

    def draw(self, event):
        x = event.x*self.image.width//self.size[0]
        y = event.y*self.image.height//self.size[1]
        r = self.radius.get()
        brush = ImageDraw.Draw(self.mask)
        if self.previous:
            brush.line([self.previous, (x,y)], fill=self.mode.get(), width=2*r+1)
        brush.ellipse((x-r,y-r,x+r,y+r), fill=self.mode.get())
        self.previous = (x,y)
        self.render()

    def undo(self):
        if self.history:
            self.mask = self.history.pop()
            self.render()

    def empty(self):
        self.remember()
        self.mask.paste(0, (0,0,*self.mask.size))
        self.render()

    def may_leave(self):
        return not self.dirty or messagebox.askyesno('확인', '현재 장의 미저장 수정을 버릴까요?')

    def back(self):
        if self.index and self.may_leave():
            self.index -= 1
            self.load()

    def close(self):
        if self.may_leave():
            self.root.destroy()

    def save(self):
        p = self.files[self.index]
        shutil.copyfile(p, self.output / p.name)
        target = self.output / self.maskname(p)
        tmp = target.with_suffix('.tmp')
        self.mask.save(tmp, format='PNG')
        tmp.replace(target)
        self.dirty = False
        if self.index+1 < len(self.files):
            self.index += 1
            self.load()
        else:
            messagebox.showinfo('마지막 장 저장', str(self.output))
            self.root.destroy()


if __name__ == '__main__':
    root = tk.Tk()
    directory = Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).parent / 'new_train_masks_153412'
    Review(root, directory)
    root.mainloop()
