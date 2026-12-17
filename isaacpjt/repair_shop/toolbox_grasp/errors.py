class GraspFailed(Exception):
    pass


def finish(reason):
    raise GraspFailed(reason)


def log(message):
    print(f'[toolbox] {message}', flush=True)
