
# WebGUI.py

  
# user GUI layout; controller logic lives in course.py for headless testing
from nicegui import ui, app
from course import Course, WIDTH, HEIGHT, CELL, POLL_S, WEB_PORT, WEB_HOST

course = Course()
# set mode text for UI labelss
MODE_TEXT = {
    "obstacle": ("MODE: PLACE OBSTACLES  -  click or drag on the grid (click again to remove it)",
                 "bg-gray-800 text-white"),
    "stop":     ("MODE: SET STOP  -  click the cell where the Roomba should stop",
                 "bg-red-700 text-white"),
}
KIND_CLASSES = {"info": "bg-gray-200 text-black", "ok": "bg-green-100 text-green-900",
                "error": "bg-red-100 text-red-800"}


def index():

    ui.label("Heinrich route planner").classes("text-2xl font-bold")
    ui.label("Simulated wheels and pose no hardware connection").classes("text-gray-600")

    def act(fn, *args):                 # redraw page logic for inplace refresh
        fn(*args)
        refresh()
    # mode set support func logging as well
    def set_mode(mode):
        course.mode = mode
        course.say("Switched to: " + ("Place obstacles" if mode == "obstacle" else "Set stop"))
        refresh()
    # return function for radio button
    def set_return(e):
        if e.value != course.return_to_start:
            course.return_to_start = e.value
            course.invalidate_route()
            refresh()

    # map editing tools changes mode on button press
    with ui.row().classes("items-center"):
        mode_btns = {
            "obstacle": ui.button("Place obstacles", on_click=lambda: set_mode("obstacle")),
            "stop": ui.button("Set stop", on_click=lambda: set_mode("stop")),
        }
        clear_btn = ui.button("Clear", on_click=lambda: act(course.clear)).props("outline")

    # full button press nice gui workflow
    with ui.row().classes("items-center"):
        flow = {
            "calc": ui.button("1. Calculate route", on_click=lambda: act(course.calculate)),
            "upload": ui.button("2. Upload route", on_click=lambda: act(course.upload)),
            "run": ui.button("3. Run route", on_click=lambda: act(course.run)),
            "stop": ui.button("Stop route", on_click=lambda: act(course.stop_robot)),
            "reset": ui.button("Reset simulation to START / east", on_click=lambda: act(course.reset_robot)),
        }
        ret_box = ui.checkbox("Return to start after stop", value=course.return_to_start,
                              on_change=set_return)

    banner = ui.label().classes("w-full p-2 font-bold")

    board = ui.interactive_image(
        size=(WIDTH * CELL, HEIGHT * CELL), on_mouse=lambda e: act(course.mouse, e),
        events=["mousedown", "mousemove"], sanitize=False
    ).style(f"width: {WIDTH * CELL}px; height: {HEIGHT * CELL}px;")

    with ui.row().classes("w-full justify-between"):
        route_label = ui.label().classes("font-bold")
        robot_label = ui.label().classes("font-bold text-blue-900")
    status = ui.label().classes("w-full p-2 rounded")

    seen = {"version": -1}

    def refresh():
        """Update everything on this page from `course`."""
        seen["version"] = course.version
        board.set_content(course.svg())
        text, classes = MODE_TEXT[course.mode]
        banner.set_text(text)
        banner.classes(replace="w-full p-2 font-bold " + classes)
        for key, b in mode_btns.items():
            b.props("color=amber text-color=black" if key == course.mode else "color=grey-4 text-color=black")
            b.set_enabled(not course.running)
        clear_btn.set_enabled(not course.running)
        en, nxt = course.enabled(), course.next_step()
        for key, b in flow.items():
            color = "negative" if (key == "stop" and en["stop"]) else ("positive" if key == nxt else "primary")
            b.props(f"color={color}")
            b.set_enabled(en[key])
        ret_box.set_enabled(not course.running)
        if ret_box.value != course.return_to_start:
            ret_box.value = course.return_to_start
        route_label.set_text(course.route_text())
        robot_label.set_text(course.robot_text())
        text, kind = course.message
        status.set_text(text)
        status.classes(replace="w-full p-2 rounded " + KIND_CLASSES[kind])

    def tick():                          # ping to get location
        course.poll()
        if seen["version"] != course.version:
            refresh()

    ui.timer(POLL_S, tick)
    refresh()


def shutdown():                          # send STOP and close robot API on exit
    if course.robot is not None:
        course.robot.close()


app.on_shutdown(shutdown)

if __name__ in {"__main__", "__mp_main__"}:

    # local browser by default for server host set ROOMBA_HOST for lan access
    ui.run(index, host=WEB_HOST, port=WEB_PORT, title="Heinrich", show=False, reload=False)
