"""Retain a small ordered Tk scene, updating only properties that changed.

The owner calls begin() and finish() around each frame and exclusively owns
the canvas until the next mode change. A topology change rebuilds the suffix
so a direction arrow or a previous chart segment cannot obscure a new label.
"""


class CanvasFrame:
    def __init__(self, canvas):
        self.canvas = canvas
        self._items = []
        self._cursor = 0
        canvas.delete("all")

    def begin(self):
        self._cursor = 0
        return self

    def finish(self):
        while len(self._items) > self._cursor:
            self.canvas.delete(self._items.pop()[0])

    def _draw(self, kind, coords, style):
        index = self._cursor
        if index < len(self._items):
            item, prior, points, options = self._items[index]
            if prior != kind or options.keys() != style.keys():
                self.finish()
            else:
                if points != coords:
                    self.canvas.coords(item, *coords)
                if options != style:
                    updates = {k: v for k, v in style.items() if options[k] != v}
                    self.canvas.itemconfigure(item, **updates)
                self._items[index] = item, kind, coords, style
                self._cursor += 1
                return item
        item = getattr(self.canvas, "create_" + kind)(*coords, **style)
        self._items.append((item, kind, coords, style))
        self._cursor += 1
        return item

    def create_text(self, *coords, **style):
        return self._draw("text", coords, style)

    def create_oval(self, *coords, **style):
        return self._draw("oval", coords, style)

    def create_line(self, *coords, **style):
        return self._draw("line", coords, style)

    def create_rectangle(self, *coords, **style):
        return self._draw("rectangle", coords, style)

    def create_image(self, *coords, **style):
        return self._draw("image", coords, style)

    def create_arc(self, *coords, **style):
        return self._draw("arc", coords, style)
