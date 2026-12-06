#define _POSIX_C_SOURCE 200809L

#include <SDL.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Use the installed XTEST runtime library.
extern Bool XTestQueryExtension(Display *, int *, int *, int *, int *);
extern Bool XTestFakeKeyEvent(Display *, unsigned int, Bool, unsigned long);
extern Bool XTestFakeButtonEvent(Display *, unsigned int, Bool, unsigned long);
extern Bool XTestFakeRelativeMotionEvent(Display *, int, int, unsigned long);

struct Viewer {
    Display *game_display;
    Window game_window;
    SDL_Window *window;
    SDL_Renderer *renderer;
    SDL_Texture *texture;
    int width, height;
    bool has_frame;
    bool captured;
    KeyCode keys[SDL_NUM_SCANCODES];
    bool buttons[10];
};

static int x11_error(Display *display, XErrorEvent *event) {
    (void)display;
    (void)event;
    return 0;
}

static Window find_game_window(Display *display) {
    Window root, parent;
    Window *children = NULL;
    unsigned int count = 0;
    Window game = None;
    if (!XQueryTree(display, DefaultRootWindow(display), &root, &parent,
                    &children, &count))
        return None;

    for (unsigned int i = 0; i < count; ++i) {
        char *title = NULL;
        if (!XFetchName(display, children[i], &title) || !title)
            continue;
        bool matches = strcmp(title, "Grand Theft Auto V") == 0;
        XFree(title);
        if (!matches)
            continue;
        XClassHint hint = {0};
        if (!XGetClassHint(display, children[i], &hint))
            continue;
        matches = hint.res_class && strcmp(hint.res_class, "steam_app_271590") == 0;
        if (hint.res_name)
            XFree(hint.res_name);
        if (hint.res_class)
            XFree(hint.res_class);
        if (matches) {
            game = children[i];
            break;
        }
    }
    if (children)
        XFree(children);
    return game;
}

static void lost_capture(struct Viewer *viewer) {
    if (!viewer->captured)
        return;
    viewer->captured = false;
    SDL_SetRelativeMouseMode(SDL_FALSE);
    SDL_SetWindowTitle(viewer->window, "GTA V — click to capture mouse");
    for (int i = 0; i < SDL_NUM_SCANCODES; ++i) {
        if (!viewer->keys[i])
            continue;
        XTestFakeKeyEvent(viewer->game_display, viewer->keys[i], False, CurrentTime);
        viewer->keys[i] = 0;
    }
    for (unsigned int button = 1; button < SDL_arraysize(viewer->buttons); ++button) {
        if (!viewer->buttons[button])
            continue;
        XTestFakeButtonEvent(viewer->game_display, button, False, CurrentTime);
        viewer->buttons[button] = false;
    }
    XFlush(viewer->game_display);
    puts("Mouse released");
    fflush(stdout);
}

static void begin_capture(struct Viewer *viewer) {
    if (!viewer->has_frame)
        return;
    if (SDL_SetRelativeMouseMode(SDL_TRUE) != 0) {
        fprintf(stderr, "GTA viewer could not lock the mouse: %s\n", SDL_GetError());
        SDL_SetWindowTitle(viewer->window, "GTA V — mouse capture unavailable");
        return;
    }
    viewer->captured = true;
    XRaiseWindow(viewer->game_display, viewer->game_window);
    XSetInputFocus(viewer->game_display, viewer->game_window,
                   RevertToParent, CurrentTime);
    XFlush(viewer->game_display);
    SDL_SetWindowTitle(viewer->window, "GTA V — mouse captured · F10 to release");
    printf("Mouse captured via SDL %s\n", SDL_GetCurrentVideoDriver());
    fflush(stdout);
}

static KeySym key_symbol(SDL_Keycode key) {
    if (key >= 0x20 && key <= 0x7e)
        return (KeySym)key;
    if (key >= SDLK_F1 && key <= SDLK_F12)
        return XK_F1 + (key - SDLK_F1);
    switch (key) {
        case SDLK_LSHIFT: return XK_Shift_L;
        case SDLK_RSHIFT: return XK_Shift_R;
        case SDLK_LCTRL: return XK_Control_L;
        case SDLK_RCTRL: return XK_Control_R;
        case SDLK_LALT: return XK_Alt_L;
        case SDLK_RALT: return XK_Alt_R;
        case SDLK_BACKSPACE: return XK_BackSpace;
        case SDLK_CAPSLOCK: return XK_Caps_Lock;
        case SDLK_PAGEUP: return XK_Page_Up;
        case SDLK_PAGEDOWN: return XK_Page_Down;
        case SDLK_KP_ENTER: return XK_KP_Enter;
        default: return XStringToKeysym(SDL_GetKeyName(key));
    }
}

static void send_key(struct Viewer *viewer, const SDL_KeyboardEvent *event) {
    bool down = event->type == SDL_KEYDOWN;
    if (event->keysym.sym == SDLK_F10 && down) {
        lost_capture(viewer);
        return;
    }
    if (!viewer->captured || event->repeat)
        return;
    SDL_Scancode index = event->keysym.scancode;
    if (down) {
        viewer->keys[index] = XKeysymToKeycode(viewer->game_display,
                                              key_symbol(event->keysym.sym));
    }
    if (viewer->keys[index]) {
        XTestFakeKeyEvent(viewer->game_display, viewer->keys[index], down, CurrentTime);
        XFlush(viewer->game_display);
    }
    if (!down)
        viewer->keys[index] = 0;
}

static void send_button(struct Viewer *viewer, const SDL_MouseButtonEvent *event) {
    bool down = event->type == SDL_MOUSEBUTTONDOWN;
    if (!viewer->captured && down && event->button == SDL_BUTTON_LEFT) {
        begin_capture(viewer);
        return;
    }
    if (!viewer->captured || event->button >= SDL_arraysize(viewer->buttons))
        return;
    unsigned int button = event->button;
    if (button == SDL_BUTTON_X1 || button == SDL_BUTTON_X2)
        button += 4;
    if (!down && !viewer->buttons[button])
        return;
    viewer->buttons[button] = down;
    XTestFakeButtonEvent(viewer->game_display, button, down, CurrentTime);
    XFlush(viewer->game_display);
}

static void send_wheel(struct Viewer *viewer, const SDL_MouseWheelEvent *event) {
    if (!viewer->captured || !event->y)
        return;
    int steps = event->direction == SDL_MOUSEWHEEL_FLIPPED ? -event->y : event->y;
    unsigned int button = steps > 0 ? 4 : 5;
    for (int i = 0; i < abs(steps); ++i) {
        XTestFakeButtonEvent(viewer->game_display, button, True, CurrentTime);
        XTestFakeButtonEvent(viewer->game_display, button, False, CurrentTime);
    }
    XFlush(viewer->game_display);
}

static bool handle_event(struct Viewer *viewer, const SDL_Event *event) {
    switch (event->type) {
        case SDL_QUIT: return false;
        case SDL_WINDOWEVENT:
            if (event->window.event == SDL_WINDOWEVENT_FOCUS_LOST)
                lost_capture(viewer);
            break;
        case SDL_MOUSEMOTION:
            if (viewer->captured && (event->motion.xrel || event->motion.yrel)) {
                XTestFakeRelativeMotionEvent(viewer->game_display, event->motion.xrel,
                                             event->motion.yrel, CurrentTime);
                XFlush(viewer->game_display);
            }
            break;
        case SDL_KEYDOWN:
        case SDL_KEYUP:
            send_key(viewer, &event->key);
            break;
        case SDL_MOUSEBUTTONDOWN:
        case SDL_MOUSEBUTTONUP:
            send_button(viewer, &event->button);
            break;
        case SDL_MOUSEWHEEL:
            send_wheel(viewer, &event->wheel);
            break;
    }
    return true;
}

static bool render_game(struct Viewer *viewer) {
    if (!viewer->game_window)
        return false;
    XWindowAttributes attrs;
    if (!XGetWindowAttributes(viewer->game_display, viewer->game_window, &attrs) ||
        attrs.map_state != IsViewable)
        return false;
    int width = attrs.width, height = attrs.height;
    XImage *frame = XGetImage(viewer->game_display, viewer->game_window, 0, 0,
                              (unsigned int)width, (unsigned int)height,
                              AllPlanes, ZPixmap);
    if (!frame)
        return false;
    if (frame->bits_per_pixel != 32 || frame->byte_order != LSBFirst ||
        frame->red_mask != 0x00ff0000 || frame->green_mask != 0x0000ff00 ||
        frame->blue_mask != 0x000000ff) {
        XDestroyImage(frame);
        return false;
    }

    if (!viewer->texture || viewer->width != width || viewer->height != height) {
        SDL_DestroyTexture(viewer->texture);
        viewer->texture = SDL_CreateTexture(viewer->renderer, SDL_PIXELFORMAT_XRGB8888,
                                             SDL_TEXTUREACCESS_STREAMING, width, height);
        viewer->width = width;
        viewer->height = height;
        SDL_RenderSetLogicalSize(viewer->renderer, width, height);
    }
    bool updated = viewer->texture &&
        SDL_UpdateTexture(viewer->texture, NULL, frame->data, frame->bytes_per_line) == 0;
    XDestroyImage(frame);
    if (!updated || SDL_RenderClear(viewer->renderer) != 0 ||
        SDL_RenderCopy(viewer->renderer, viewer->texture, NULL, NULL) != 0)
        return false;

    // XGetImage never includes the cursor, so draw the live :52 pointer for aim.
    if (viewer->captured) {
        Window root_ret, child_ret;
        int root_x = 0, root_y = 0, win_x = 0, win_y = 0;
        unsigned int mask = 0;
        if (XQueryPointer(viewer->game_display, viewer->game_window, &root_ret,
                          &child_ret, &root_x, &root_y, &win_x, &win_y, &mask)) {
            SDL_SetRenderDrawColor(viewer->renderer, 255, 230, 0, 255);
            SDL_RenderDrawLine(viewer->renderer, win_x - 10, win_y, win_x + 10, win_y);
            SDL_RenderDrawLine(viewer->renderer, win_x, win_y - 10, win_x, win_y + 10);
        }
    }

    SDL_RenderPresent(viewer->renderer);
    if (!viewer->has_frame) {
        printf("Rendering GTA V window 0x%lx at %dx%d\n", viewer->game_window, width, height);
        fflush(stdout);
        viewer->has_frame = true;
    }
    return true;
}

int main(int argc, char **argv) {
    if (argc != 2) {
        fprintf(stderr, "Expected path to the :52 authority file\n");
        return 2;
    }
    struct Viewer viewer = {0};
    const char *desktop_auth = SDL_getenv("XAUTHORITY");
    char *saved_auth = desktop_auth ? strdup(desktop_auth) : NULL;
    setenv("XAUTHORITY", argv[1], 1);
    viewer.game_display = XOpenDisplay(":52");
    if (saved_auth) {
        setenv("XAUTHORITY", saved_auth, 1);
        free(saved_auth);
    } else {
        unsetenv("XAUTHORITY");
    }
    if (!viewer.game_display) {
        fprintf(stderr, "Could not open the GTA display :52\n");
        return 1;
    }
    XSetErrorHandler(x11_error);
    int event_base, error_base, xtest_major, xtest_minor;
    if (!XTestQueryExtension(viewer.game_display, &event_base, &error_base,
                             &xtest_major, &xtest_minor)) {
        fprintf(stderr, "GTA display :52 does not support XTEST input\n");
        XCloseDisplay(viewer.game_display);
        return 1;
    }
    SDL_SetHint(SDL_HINT_MOUSE_RELATIVE_MODE_WARP, "0");
    SDL_SetHint(SDL_HINT_MOUSE_RELATIVE_SCALING, "0");
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "SDL video init failed: %s\n", SDL_GetError());
        XCloseDisplay(viewer.game_display);
        return 1;
    }
    viewer.window = SDL_CreateWindow("GTA V — click to capture mouse",
                                     SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                     960, 600, SDL_WINDOW_RESIZABLE);
    if (viewer.window)
        viewer.renderer = SDL_CreateRenderer(viewer.window, -1, 0);
    if (!viewer.renderer) {
        fprintf(stderr, "Could not create GTA viewer: %s\n", SDL_GetError());
        SDL_DestroyWindow(viewer.window);
        SDL_Quit();
        XCloseDisplay(viewer.game_display);
        return 1;
    }
    printf("GTA viewer desktop driver: %s\n", SDL_GetCurrentVideoDriver());
    fflush(stdout);

    bool running = true;
    Uint64 next_frame = 0;
    Uint64 next_search = 0;
    while (running) {
        SDL_Event event;
        if (SDL_WaitEventTimeout(&event, 10)) {
            running = handle_event(&viewer, &event);
            while (running && SDL_PollEvent(&event))
                running = handle_event(&viewer, &event);
        }
        Uint64 now = SDL_GetTicks64();
        if (!viewer.game_window && now >= next_search) {
            viewer.game_window = find_game_window(viewer.game_display);
            next_search = now + 500;
        }
        if (viewer.game_window && now >= next_frame) {
            if (!render_game(&viewer)) {
                lost_capture(&viewer);
                viewer.has_frame = false;
                viewer.game_window = None;
            }
            next_frame = now + 40;
        }
    }
    lost_capture(&viewer);
    SDL_DestroyTexture(viewer.texture);
    SDL_DestroyRenderer(viewer.renderer);
    SDL_DestroyWindow(viewer.window);
    SDL_Quit();
    XCloseDisplay(viewer.game_display);
    return 0;
}
