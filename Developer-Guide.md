### Code Format

Crocoddyl CI also checks code format (for both c++ and Python code) as effort to maximize readability and maintainability. Depending on the language, c++ or Python, we use different format policies which are tested with [Gepetto/linters](https://github.com/gepetto/linters) repository. For c++ code, Crocoddyl uses Google format convention, instead for Python code it follows [flake8 rules](http://flake8.pycqa.org/en/latest/) with a maximum length of 119 characters.

Despite that Crocoddyl follows the strict code format, you don't need to learn each specific detail of these formatting rules. For that, you have two options:
1. configuration your IDE to lint your code automatically (or check it), and
2. let our linter to adjust your code.

Here we explain how to do the later. Before starting with it, you need to clone **Gepetto/linter** repository, i.e.

		git clone git@github.com:Gepetto/linters.git
		sudo apt install clang-format-6.0
		pip install --user flake8, isort, yapf

*Please note that with the following instructions your current code will be written*

#### Linting your c++ code
		cd ${YOUR_CROCCODDYL_SOURCE_PATH}
		${YOUR_GEPETTO_LINTER_PATH}/check-clang-format.sh -rm -v . -w .

#### Linting your Python code
		cd ${YOUR_CROCCODDYL_SOURCE_PATH}
		flake8 .
		yapf -dr .


### Design pattern
To be described
