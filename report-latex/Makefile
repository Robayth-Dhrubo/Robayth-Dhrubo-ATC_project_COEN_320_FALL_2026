# Build the submitted report. Three passes so the table of contents and all
# cross-references resolve.
.PHONY: all clean

all: report.pdf

report.pdf: report.tex sample_frame.txt
	pdflatex -interaction=nonstopmode -halt-on-error report.tex > /dev/null
	pdflatex -interaction=nonstopmode report.tex > /dev/null
	pdflatex -interaction=nonstopmode report.tex > /dev/null
	@pages=$$(pdfinfo report.pdf | awk '/^Pages:/{print $$2}'); \
	 if [ "$$pages" -lt 10 ]; then \
	     echo "ERROR: report is $$pages pages, the minimum is 10"; exit 1; \
	 fi; \
	 echo "report.pdf: $$pages pages"

clean:
	rm -f report.aux report.log report.out report.toc report.pdf
