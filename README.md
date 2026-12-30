<p align="center">
    <img src="docs/images/BulletEngine.png" alt="BulletEngine Logo" width="350">
</p>

<p align="center">
  <i>powered by</i>
</p>

<p align="center">

  <a href="https://github.com/admtrv/BulletPhysics">
    <img src="docs/images/BulletPhysics.png" alt="BulletPhysics Logo" height="70">
  </a>

  <a href="https://github.com/admtrv/BulletRender">
    <img src="docs/images/BulletRender.png" alt="BulletRender Logo" height="70">
  </a>
  
</p>

Small but complete cross-platform 3D/2D game engine in C++ with Lua scripting. It combines a graphics engine module and a physics engine module under an ECS-based architecture, with an editor and its own project and scene workflow. The engine follows one core principle: provide a small, solid foundation for common needs, and leave the game-specific architecture to the programmer.

<p align="center">
    <img src="docs/images/Scene2.gif" alt="Demo Editor" width="650">
</p>

## Features

- **2D/3D** modes do not limit you to one format, you can mix them freely in one game
- **Entities** live in a flat world and hold their components, transforms form parent-child hierarchy
- **Components** are pieces of behavior an entity is made of, attached and detached while world runs
- **Reflection** is C++26 static reflection, editor and scene format read a component off its own declaration
- **Editor** shows the whole project, world is built and played without leaving it
- **Scripting** in Lua, small language that embeds into engine, this is where game itself is written, see [documentation](docs/SCRIPTING.md)
- **UI** is drawn by scripts over the game, text and images placed in pixels
- **Multithreading** uses a worker pool with one thread left to main loop, jobs run in background and finish on it
- **Events** carry what happened by name, so one script answers another without knowing it
- **Scenes** save as readable text, so they can be read and fixed by hand as well as by editor
- **Prefabs** keep an entity with everything below it, place it back anywhere
- **Assets** of any kind are handled the same way, read off main thread, and reload on the fly when file changes
- **Build** turns project into standalone game, for any platform from any editor

## Demos

<p align="center">
    <img src="docs/images/Scene1.gif" alt="Demo Model" width="650">
</p>

<p align="center">
    Textured model under a skybox, moved by a script
</p>

<br>

<p align="center">
    <img src="docs/images/Scene2.gif" alt="Demo UI" width="650">
</p>

<p align="center">
    Small game showing physics interactions and score drawing
</p>

<br>

<p align="center">
    <img src="docs/images/Scene3.gif" alt="Demo Sprites" width="650">
</p>

<p align="center">
    2D character controller driven by a sprite sheet animator
</p>

Demo project is in [Game](https://github.com/admtrv/Game).

## Dependencies

Requires C++26 and GCC 16 for static reflection support.

Modules come as submodules, their dependencies apply here too:

- [BulletRender](https://github.com/admtrv/BulletRender) for graphics
- [BulletPhysics](https://github.com/admtrv/BulletPhysics) for physics

Bundled in `external/`:

- **Lua** and **sol2** for scripting
- **miniaudio** for sound

To build it yourself:

```
git clone --recursive --shallow-submodules https://github.com/admtrv/BulletEngine.git
cmake -S . -B build
cmake --build build -j
```

## Platforms

| | Linux x86_64 | macOS arm64 | Windows x86_64 |
|---|---|---|---|
| **Editor** | yes | yes | yes |
| **Games** | yes (executable + package) | yes (`.app`) | yes (`.exe` + package) |
| **Requires** | Ubuntu 24.04 or newer | macOS 15 or newer | Windows 10 or newer |

Ready builds are in [Releases](https://github.com/admtrv/BulletEngine/releases).

## Structure

```
src/
├── app/          app, scheduler and task executor
├── ecs/          entities, components, systems
├── script/       lua runtime and script api
├── scene/        reading and writing scenes and prefabs
├── audio/        sound output
├── assets/       registry and loaders
├── files/        project folder and game package
├── project/      project, its tree and settings
├── build/        game export
├── reflect/      type description
├── interface/    editor panels
└── io/           logging
```

## Future Work

What comes next:

- **Animations**
